# hayakoe_ros

Text-to-speech with [HayaKoe](https://github.com/LemonDouble/hayakoe), a fast Japanese TTS based on Style-Bert-VITS2 that runs on CPU with ONNX and needs no torch.
The launch arguments and topics match `voicevox/voicevox_texttospeech.launch.xml`, so you can swap the two.

HayaKoe is a Python library, so `hayakoe_server` (`hayakoe_ros/server.py`) runs it in its own venv behind a VOICEVOX-compatible HTTP API (`/speakers`, `/audio_query`, `/synthesis`, port 50022). The ROS nodes call that API.

```bash
# Once: create the venv (~/.local/share/hayakoe_ros/venv) and install hayakoe
ros2 run hayakoe_ros setup_venv            # CPU
# ros2 run hayakoe_ros setup_venv --gpu    # CUDA (torch)

source ~/semi/s.bash   # use the same ROS_DOMAIN_ID as the chat side
ros2 launch hayakoe_ros hayakoe_texttospeech.launch.xml output_type:=audio volume_scale:=1.0

# Choose the speakers and the style
ros2 launch hayakoe_ros hayakoe_texttospeech.launch.xml output_type:=audio \
  speakers:=jvnv-F1-jp,amitaro_normal default_speaker:=jvnv-F1-jp-Happy
ros2 run hayakoe_ros list_speakers
```

| | output_type:=wav | output_type:=audio |
|---|---|---|
| `robotsound_jp/text` (std_msgs/String) | sound_play plays it | published on `audio` |
| `robotsound_jp` (SoundRequest topic / action) | sound_play | `hayakoe_audio` |
| `audio` / `audio_info` (audio_common_msgs) | - | mono S16LE, `sample_rate` Hz |

- Models are downloaded from `lemondouble/hayakoe` on HuggingFace to `~/.cache/hayakoe` (`HAYAKOE_CACHE`) on first start.
- Each loaded speaker uses about 330 MB of RAM, on top of about 1.1 GB for the first one.
- Style IDs are `crc32('speaker-style') & 0x7fffffff`. You can also give a name prefix such as `jvnv-M1-jp-Angry`.
- Synthesized WAV files are cached in `~/.ros/hayakoe/`.
- License: HayaKoe code is AGPL-3.0. The JVNV models are CC BY-SA 4.0.
