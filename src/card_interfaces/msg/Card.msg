# One card found by card_detection (mirrors card_detection.cd_node.Card)

# "Ace" ... "King" / "Spades", "Hearts", "Diamonds", "Clubs", or "Unknown"
string rank
string suit

# Template-matching difference of the chosen rank/suit (lower is a better match, inf if not read)
float32 rank_diff
float32 suit_diff

# False if the card was too small in the image to read (rank/suit are then "Unknown")
bool readable

# Card centre in the image, in pixels
int32 x
int32 y

# 4 corner points in the image (pixels), clockwise from the card's top-left: x0, y0, x1, y1, x2, y2, x3, y3
float32[8] outline

# Length of the card's short side in the image, in pixels
float32 pixel_width

# Distance from the camera in metres (depth along the optical axis), NaN if unknown
float32 distance
