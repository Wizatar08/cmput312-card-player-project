import rclpy
from enum import Enum, auto
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger
from card_interfaces.msg import Card, CardArray
from custom_actions.action import DealCard

PLAYER_COUNT = 1

# Blackjack value of each rank (Aces start as 11 and drop to 1 if the hand would bust)
RANK_VALUES = {
    "Ace": 11, "Two": 2, "Three": 3, "Four": 4, "Five": 5, "Six": 6, "Seven": 7,
    "Eight": 8, "Nine": 9, "Ten": 10, "Jack": 10, "Queen": 10, "King": 10,
}

# A new card must be read the same way in this many camera frames in a row before
# it is accepted, so one misread frame can't put the wrong card in a hand
CARD_CONFIRM_FRAMES = 5


class Player():
    player_id_counter = 0

    def __init__(self):
        self.id = Player.player_id_counter
        # Auto Increment player ID
        Player.player_id_counter += 1
        self.hand = []
        self.score = 0
        self.is_dealer = False
        self.is_busted = False
        self.has_blackjack = False
        self.is_standing = False

    def clear_hand(self):
        self.hand = []
        self.score = 0
        self.is_busted = False
        self.has_blackjack = False
        self.is_standing = False

    def add_card(self, card):
        self.hand.append(card)
        self.score = sum(RANK_VALUES[c.rank] for c in self.hand)
        # Count Aces as 1 instead of 11 while the hand would otherwise bust
        soft_aces = sum(1 for c in self.hand if c.rank == "Ace")
        while self.score > 21 and soft_aces > 0:
            self.score -= 10
            soft_aces -= 1
        if self.score > 21:
            self.is_busted = True
        elif self.score == 21:
            self.has_blackjack = True


class Dealer(Player):
    def __init__(self):
        super().__init__()
        self.id = 0
        self.is_dealer = True

    def should_hit(self, scores):
        # Dealer hits on 16 or less, stands on 17 or more
        # Dealer stops hitting if they have the largest score
        return self.score < 17 or not (self.score > max(scores))


class GameState(Enum):
    IDLE = auto()   # waiting for a "start game" trigger
    DEALING_INITIAL = auto()   # dealing initial cards to players and dealer
    PLAYER_TURN = auto()   # waiting for hit/stand decision
    DEALER_TURN = auto()   # dealer auto-plays
    EVALUATING = auto()   # compute winner, announce
    ROUND_OVER = auto()   # cleanup, wait briefly, go to IDLE
    FAULT = auto()   # unrecoverable error


class GameLogicNode(Node):
    def __init__(self):
        super().__init__('game_logic_node')
        self.state = GameState.IDLE
        self.player = Player()
        self.scores = [0 for _ in range(PLAYER_COUNT)]
        self.dealer = Dealer()

        self.waiting_for_card = None
        self.deal_done = False          # True once the arm has finished placing the card
        self._candidate = None          # (rank, suit) of the new card currently being confirmed
        self._candidate_frames = 0      # consecutive frames the candidate has been seen

        # Cards seen by the camera (this is how dealt cards get into hands)
        self.create_subscription(CardArray, 'card_detection/cards', self.on_cards, 10)

        # Action client (to deal the cards)
        self.deal_client = ActionClient(self, DealCard, 'deal_card')
        self.deal_queue = []

        self.create_service(Trigger, '/start_game',   self.on_start_game)
        self.create_service(Trigger, '/player_hit',   self.on_hit)
        self.create_service(Trigger, '/player_stand', self.on_stand)
        self.create_service(Trigger, '/deal_done', self.on_deal_done)

    # --- Callbacks --- #

    def on_start_game(self, req, resp):
        if self.state in (GameState.IDLE, GameState.ROUND_OVER):
            self.get_logger().info("Starting game...")
            self._begin_round()
            resp.success = True
        else:
            resp.success = False
        return resp

    def on_cards(self, msg: CardArray):
        # Only look for a new card once the arm has finished dealing it
        if self.waiting_for_card is None or not self.deal_done:
            self._candidate, self._candidate_frames = None, 0
            return

        # The new card is a readable card on the table that isn't already in a hand
        in_hands = {(c.rank, c.suit) for c in self.player.hand + self.dealer.hand}
        new_cards = [c for c in msg.cards
                     if c.readable and c.rank in RANK_VALUES and c.suit != "Unknown"
                     and (c.rank, c.suit) not in in_hands]

        if len(new_cards) != 1:
            # Nothing new yet, or more than one candidate (ambiguous): wait for a clearer frame
            if len(new_cards) > 1:
                self.get_logger().warn(
                    f'{len(new_cards)} unknown cards on the table, waiting for only one',
                    throttle_duration_sec=2.0)
            self._candidate, self._candidate_frames = None, 0
            return

        card = new_cards[0]
        key = (card.rank, card.suit)
        if key == self._candidate:
            self._candidate_frames += 1
        else:
            self._candidate, self._candidate_frames = key, 1

        if self._candidate_frames >= CARD_CONFIRM_FRAMES:
            self._candidate, self._candidate_frames = None, 0
            self.on_card(card)

    def on_card(self, card: Card):
        # Card detection is the ONLY source of truth for card identity.
        if self.waiting_for_card is None:
            self.get_logger().warn(f'Unexpected card seen: {card.rank}')
            return
        # Assume card is for dealer unless otherwise specified
        hand_owner = self.player if self.waiting_for_card == 'player' else self.dealer
        hand_owner.add_card(card)
        self.get_logger().info(
            f'{self.waiting_for_card} got {card.rank} of {card.suit} (score {hand_owner.score})')

        # update scores
        self.scores[self.player.id] = self.player.score

        # reset for next card
        self.waiting_for_card = None
        self._advance_after_deal()

    def on_deal_done(self, req, resp):
        self.get_logger().info(f'Deal done for {self.waiting_for_card}')
        self._advance_after_deal()
        resp.success = True
        return resp

    def on_hit(self, req, resp):
        if self.state != GameState.PLAYER_TURN:
            resp.success = False
            return resp
        self._request_deal('player')
        resp.success = True
        return resp

    def on_stand(self, req, resp):
        if self.state != GameState.PLAYER_TURN:
            resp.success = False
            return resp
        self._enter_dealer_turn()
        resp.success = True
        return resp

    def tick(self):
        # TODO: Handle ROUND_OVER -> IDLE TRANSITION
        pass

    # --- State Transitions --- #

    def _begin_round(self):
        self.state = GameState.DEALING_INITIAL
        self.player.clear_hand()
        self.dealer.clear_hand()
        self.deal_queue = ['player', 'dealer', 'player', 'dealer']
        self._next_deal()

    def _next_deal(self):
        # deal queue is empty for start of round
        if not self.deal_queue:
            self._enter_player_turn()
        else:
            self._request_deal(self.deal_queue.pop(0))

    def _request_deal(self, target):
        self.waiting_for_card = target
        self.deal_done = False

        # Dealing the card recieves no card,
        goal = DealCard.Goal(target=target)
        self.deal_client.wait_for_server()
        self.deal_client.send_goal_async(goal).add_done_callback(
            self._on_deal_goal_response)

    def _on_deal_goal_response(self, future):
        gh = future.result()
        if not gh.accepted:
            self._enter_fault('deal rejected')
            return
        gh.get_result_async().add_done_callback(self._on_deal_result)

    def _on_deal_result(self, future):
        # Result only confirms the robot moved. The card itself
        # arrives via on_card() — that's what advances us.
        if not future.result().result.success:
            self._enter_fault('deal failed')
            return
        self.deal_done = True

    def _enter_fault(self, reason):
        self.state = GameState.FAULT
        self.waiting_for_card = None
        self.get_logger().error(f'Game fault: {reason}')

    def _advance_after_deal(self):
        if self.state == GameState.DEALING_INITIAL:
            self._next_deal()
        elif self.state == GameState.DEALER_TURN:
            self._dealer_step()
        elif self.state == GameState.PLAYER_TURN and self.player.is_busted:
            self._enter_dealer_turn()
        else:
            self._enter_player_turn()

    def _enter_player_turn(self):
        # TODO: Add Player Input Logic using Player Input Node
        self.state = GameState.PLAYER_TURN
        if self.player.has_blackjack:
            self._enter_dealer_turn()

    def _enter_dealer_turn(self):
        self.state = GameState.DEALER_TURN
        self._dealer_step()

    def _dealer_step(self):
        if self.dealer.should_hit(self.scores):
            self._request_deal('dealer')
        else:
            self._enter_evaluating()

    def _score_round(self):
        p, d = self.player.score, self.dealer.score
        if self.player.is_busted:
            return f'Dealer wins (player bust with {p})'
        if self.dealer.is_busted:
            return f'Player wins (dealer bust with {d})'
        if p > d:
            return f'Player wins ({p} vs {d})'
        if d > p:
            return f'Dealer wins ({d} vs {p})'
        return f'Push ({p} vs {d})'

    def _enter_evaluating(self):
        self.state = GameState.EVALUATING
        winner = self._score_round()
        self.get_logger().info(f'Round result: {winner}')
        # publish announcement, then:
        # TODO: Make the robot do a dance if it wins lol
        self.state = GameState.ROUND_OVER
        self._round_over_time = self.get_clock().now()


def main(args=None):
    # Initialization
    rclpy.init(args=args)
    node = GameLogicNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
