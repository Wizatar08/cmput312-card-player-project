Calibration for the roll + five-bar haptic arm
(three EaglePower 8308 motors, each on a moteus r4)

Controllers

  ID 1  roll
  ID 2  right five-bar motor
  ID 3  left five-bar motor

Commutation calibration

  moteus_tool --calibrate needs the rotor to make full turns, which the
  joints can't do with the links on. encoder_cal_partial.py does the same
  job over the range a joint can reach. How to run it is at the top of the
  file. It needs the moteus and numpy Python packages.

  All three controllers are calibrated and the result is saved on them, so
  there is nothing to run unless an encoder magnet is moved or a controller
  is swapped to another motor.

  Logs of the three runs that are saved on the controllers:

    roll   encoder_cal_id1_20261030-122633.json   --range-deg 120
    right  encoder_cal_id1_20261028-135555.json   --range-deg 250
    left   encoder_cal_id3_20261029-223105.json   --range-deg 250

  The right motor's log says id1 because its controller was ID 1 at the
  time. It is ID 2 now.

Home pose (calibration.json)

  raw_home is the position each controller reports, in revolutions, with
  the arm held at home: both proximal links horizontal, the handle centred
  above the motor axis, roll level. The order is roll, left, right:

    ID 1  roll    0.2410
    ID 3  left   -0.0757
    ID 2  right   0.5817

  The demo code turned a reported position into a joint angle with

    angle = home angle + sign * 2*pi * (position - raw_home)

  with position - raw_home wrapped to +-0.5 rev, signs +1 (roll), +1 (left),
  -1 (right), and home angles 0 (roll), 180 deg (left), 0 (right).

  Check it before relying on it: hold the arm at home and compare what the
  controllers report with the numbers above. If they differ, record new ones.
