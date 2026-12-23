# g1_chat

`/speech_to_text` (SpeechRecognitionCandidates) -> Gemini -> `/robotsound_jp` (String).

    pip install google-genai python-dotenv      # no pixi needed
    echo GEMINI_API_KEY=xxxx > .env             # or export GEMINI_API_KEY
    cd colcon_ws && colcon build --packages-select g1_chat && source install/setup.bash

    # speech recognition (separate, see g1_ros PR#55 / jsk_3rdparty ros_speech_recognition)
    ros2 launch ros_speech_recognition speech_recognition.launch.xml engine:=GoogleCloudStream \
      language:=ja-JP audio_topic:=/microphone/audio launch_sound_play:=false \
      google_cloud_credentials_json:=/path/to/api.json

    ros2 launch g1_chat chat.launch.py env_file:=/path/to/.env
    # or both: ros2 launch g1_chat chat.launch.py stt:=true google_cloud_credentials_json:=...

The robot's voice is played by whatever serves the `/robotsound_jp` action
(`sound_play_msgs/action/SoundRequest`, `SAY` + `PLAY_ONCE`, e.g. jsk_3rdparty voicevox with
`output_type:=audio`, `ros2 launch voicevox voicevox_texttospeech.launch.xml output_type:=audio`).
This is the default (`speech_mode:=action`): replies are queued one goal at a time, and the
microphone input is ignored until the goal finishes (+ `speech_margin`). `speaker` is passed as `arg2`
(voicevox speaker id or name; empty = server default). `speech_action` changes the action name.
`speech_mode:=topic` publishes `std_msgs/String` on `/robotsound_jp/text` instead (fire-and-forget;
the speaking time is then estimated from the text length with `sec_per_char`, `speech_margin`).

## Conversation loop and gather

Replies are one turn at a time; what the user says while the robot is thinking is merged into
the next turn. With `gather_file` (see `config/gather.yaml`) the robot chats while finding out
the listed items (name, drink, ...), nudges after `nudge_sec` of silence, closes once all
required items are known, and publishes the JSON answers on `/chat/gather_result`.

    ros2 launch g1_chat chat.launch.py gather_file:=$(ros2 pkg prefix g1_chat)/share/g1_chat/config/gather.yaml
    ros2 service call /chat/start_gather std_srvs/srv/Trigger   # restart
    ros2 topic echo /chat/gather_result

Extra pip/apt deps: `pip install jsonschema` (or apt python3-jsonschema).

## Item types

Each item in the gather yaml has a `type` (default `question`) and its own finish condition:

| type | what the robot does | done when |
|---|---|---|
| `question` | asks for a value (`schema`) | a valid value is given -> in `/chat/gather_result` `answers` |
| `chat` | free small talk about `description` | `done_when` holds, not before `min_turns` user turns, forced after `max_turns` |
| `instruct` | tells the user to do `description` | `done_when` holds (agreed / seen doing it with `image: true`); a refusal -> asks again |

`done_when` is plain text judged by Gemini (defaults per type). chat/instruct items have no
value; they show up as `done` in `status`. See `config/gather.yaml`.

## Camera image for some items

An item with `image: true` in the gather yaml gets the latest camera frame attached (to the
reply and to the answer extraction) while the robot is working on it; the image is not kept in
the history. The node subscribes to `image_topic` (`sensor_msgs/CompressedImage`, default
`/head_camera/d435/color/image_raw/compressed`; `""` disables); frames older than
`image_max_age` (3 s) are not used and the robot just asks normally.

## Keyboard / CLI mode

No microphone or speech recognition needed; replies are printed, not spoken:

    ros2 run g1_chat chat_cli                       # plain chat
    ros2 run g1_chat chat_cli --ros-args -p gather_file:=<path>/gather.yaml
    ros2 run g1_chat chat_cli --ros-args -p speak:=true   # also speak via /robotsound_jp

Commands: `/reset`, `/start` (gather), `/stop`, `/quit`. Use `ros2 run` (not `ros2 launch`,
which does not forward stdin). The gather result is printed as JSON on `/chat/gather_result`.

## Gestures (function calling -> g1_animation)

With `g1_animation` running (`ros2 run g1_animation animation_server`), Gemini gets a `play_animation`
tool and picks a body animation (butler, talking, laughing, happy, smile, grin, crying, surprised,
angry) to go with each reply; the goal is sent to `/g1_animation/animate` and the robot keeps
talking while it moves. Without the server the tool just answers "unavailable". Parameters:
`animation` (default true), `animation_action`. Build `g1_animation_interfaces` and `g1_animation`
first (`colcon build --packages-select g1_animation_interfaces g1_animation g1_chat`).


## Eye expressions (function calling -> eye_display)

Gemini also gets a `set_eye_expression` tool and picks an eye expression (normal, blink, surprised,
sleepy, angry, sad, happy) for each reply. It is published as `std_msgs/String` on
`/right/eye_display/eye_status` and `/left/eye_display/eye_status` and stays until the next one.
Without the eyes connected the tool just answers "unavailable". Parameters: `eyes` (default true),
`eye_names` (must match `names:` of the eye_asset_file loaded by eye_display), `eye_topics`.

    # eye_display (jsk_3rdparty) built and sourced in another workspace, firmware flashed
    ros2 launch g1_chat chat.launch.py eye_display:=true port_right:=/dev/ttyACM0 port_left:=/dev/ttyACM1
    # or run eye_display separately: ros2 launch eye_display demo_dual.launch.py ...

The eye firmware runs on ROS domain 0 unless built with `-DEYE_ROS_DOMAIN_ID=<id>`; the chat node
must use the same `ROS_DOMAIN_ID`, otherwise the eyes never change.
