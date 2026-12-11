# Xbox gamepad + "hello" gesture

## One-time setup (Jetson)
    sudo apt install ros-humble-joy
    ls /dev/input/js*          # dongle plugged in + pad switched on -> /dev/input/js0

## Run
    ros2 launch QuadPkg robot.launch.py            # bridge + controller + gamepad
    ros2 launch QuadPkg robot.launch.py joy:=false # without the gamepad

## Buttons (config/joystick.yaml)
| Button | Does |
|---|---|
| START | motors ON (robot parked in the sit pose first) |
| A | stand |
| hold LB + left stick | up/down = walk forward/back, left/right = turn |
| D-pad up / down | speed 100 / 75 / 50 / 25 % |
| Y | hello with the front-RIGHT leg |
| X | hello with the front-LEFT leg |
| RB | stop (also ends a hello early, foot goes down safely) |
| B | sit |
| BACK or XBOX | motors OFF (limp, hold the robot) |

Keyboard teleop still works too: H = hello (front-right), J = hello (front-left), SPACE = stop.

## Hello
Only starts while standing still (~13 s): body leans back and away from the waving leg, foot
lifts, waves 3 times, comes down, body returns. Tune in config/quad_params.yaml (hello_*),
no rebuild needed. Tips toward the waving leg -> hello_shift_x 0.06 / hello_roll 0.02.

## Buttons wrong?
    ros2 topic echo /joy       # press a button: the index that turns 1 is its number
Edit button_commands in config/joystick.yaml.
