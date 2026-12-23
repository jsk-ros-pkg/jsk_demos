# aivisspeech

Text-to-speech with [AivisSpeech Engine](https://github.com/Aivis-Project/AivisSpeech-Engine).
The launch arguments and topics match `voicevox/voicevox_texttospeech.launch.xml`, so you can swap the two.

```bash
# The first run pulls the docker image and downloads the default models (~1 GB)
ros2 launch aivisspeech aivisspeech_texttospeech.launch.xml output_type:=audio volume_scale:=1.0

# List the speakers (style IDs are large, and some are negative)
ros2 run aivisspeech list_speakers
ros2 launch aivisspeech aivisspeech_texttospeech.launch.xml output_type:=audio default_speaker:=<style id or name>

# Use an engine that is already running (e.g. the AivisSpeech app)
ros2 launch aivisspeech aivisspeech_texttospeech.launch.xml output_type:=audio use_docker:=false
```

| | output_type:=wav | output_type:=audio |
|---|---|---|
| `robotsound_jp/text` (std_msgs/String) | sound_play plays it | published on `audio` |
| `robotsound_jp` (SoundRequest topic / action) | sound_play | `aivisspeech_audio` |
| `audio` / `audio_info` (audio_common_msgs) | - | mono S16LE, `sample_rate` Hz |

- `default_speaker`: a style ID, or the start of a `speaker-style` name such as `まお`. An empty value uses the engine's first style.
- Synthesized WAV files are cached in `~/.ros/aivisspeech/`. Delete `speakers.json` there after you add a model.
- Do not run this together with voicevox_texttospeech, because both serve `robotsound_jp`.
