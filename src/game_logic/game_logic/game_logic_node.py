import rclpy
from enum import Enum, auto
from rclpy.node import Node
from rclpy.action import Trigger, ActionClient
from card_detection.cd_node import Card
from custom_actions.action import DealCard

# TODO: Set this at runtime
PLAYER_COUNT = 1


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
        self.score += card.value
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
        # TODO: Implement multiple players
        self.player = Player()
        self.scores = [0 for _ in range(PLAYER_COUNT)]
        self.dealer = Dealer()

        # TODO: refactor into player ID system
        # Is 'player', 'dealer', or None
        self.waiting_for_card = None

        # Action client (to deal the cards)
        self.deal_client = ActionClient(self, DealCard, 'deal_card')
        self.deal_queue = []

        self.create_service(Trigger, '/start_game',   self.on_start_game)
        self.create_service(Trigger, '/player_hit',   self.on_hit)
        self.create_service(Trigger, '/player_stand', self.on_stand)

    # --- Callbacks --- #

    def on_start_game(self, req, resp):
        if self.state == GameState.IDLE:
            # TODO: Select number of players, create player objects
            self.get_logger().info("Starting game...")
            self._begin_round()
            resp.success = True
        else:
            resp.success = False
        return resp

    def on_card(self, card: Card):
        # Card detection is the ONLY source of truth for card identity.
        if self.waiting_for_card is None:
            self.get_logger().warn(f'Unexpected card seen: {card.rank}')
            return
        # Assume card is for dealer unless otherwise specified
        (self.player if self.waiting_for_card == 'player'
         else self.dealer).add_card(card)

        # update scores
        self.scores[self.player.id] = self.player.score

        # reset for next card
        self.waiting_for_card = None
        self._advance_after_deal()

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
        # TODO: Populate based on # of players
        # half_deal_queue = [i for i in range(PLAYER_COUNT + 1)]
        # self.deal_queue = half_deal_queue + half_deal_queue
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

        # Dealing the card recieves no card,
        goal = DealCard.Goal(target_player=target)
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

    def _advance_after_deal(self):
        if self.state == GameState.DEALING_INITIAL:
            self._next_deal()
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
    except KeyboardInterrupt:
        pass
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
