# Emotional Text-to-Speech in Human-Robot Storytelling

BSc Artificial Intelligence thesis, University of Groningen (2025).
**Question:** when a social robot tells a story with an *emotional* voice instead of a flat one, do listeners show more of that emotion on their faces?

The repo contains the full experiment software that ran on a **QTrobot RD-V2** humanoid robot, and the analysis pipeline that turned the recorded sessions into statistics.

## How it works

```
 participant speaks ──► speech recognition (Whisper / SpeechRecognition)
                              │
                              ▼
        LLM (OpenRouter / OpenAI) writes the next story turn,
        steered toward a target emotion (7 emotions, random order)
                              │
                              ▼
   text-to-speech: emotional OpenAI TTS  vs  emotionless voice
                              │
                              ▼
   QTrobot speaks + shows a matching face (ROS topics)
                              │
                              ▼
   camera records the listener ──► session log + video per turn
                              │
                              ▼
   py-feat facial-expression analysis ──► statistics ──► charts
```

## Repository layout

| Path | What it is |
|---|---|
| `main.py` | The storytelling game: runs a session, alternates story turns, switches voice conditions |
| `modules/llm_api/` | LLM client (OpenRouter / OpenAI) |
| `modules/mic_to_text/` | Speech recognition (Google SR and Whisper) |
| `modules/text_to_speech/` | Four TTS engines: emotional OpenAI TTS, emotionless, semi-robotic, QTrobot native |
| `modules/video_recording/`, `modules/logging/` | Per-turn video capture and JSON session logs |
| `modules/visual_au_detection/` | Live facial action-unit detection |
| `src/story_switch/` | ROS (Noetic) package: story manager, speech synthesis, speech recognition and vision nodes |
| `video_analysis/` | Batch py-feat processing of the recorded videos, statistical analysis and plots (ran on the university HPC cluster) |
| `analyze_logs.py`, `streamlined_analysis.py` | Session-log and results analysis |

## Study and results

- Within-subjects design: 10 University of Groningen students, 7 target emotions × 2 voice conditions, randomized order.
- Facial-expression intensity (0–1) measured with **py-feat**, analysed with a two-way repeated-measures ANOVA.
- The expressive voice **strongly increased happy expressions (Cohen's d = 1.36)**, but did not elicit the negative emotions; the emotionless voice produced more neutral expressions.

The charts in `video_analysis/results/visualizations/` come from the exploratory analysis run; the final statistics are in the thesis.

**Privacy:** participant videos and session logs are not in this repository. Participants are only identified by codes (P1, P2, …).

## Running it

Requires Ubuntu 20.04, ROS Noetic, Python 3.8 and (for the full setup) a QTrobot.

```bash
pip install -r requirements.txt
cp .env.example .env        # add your own API keys
python main.py
```

Video analysis:

```bash
pip install -r video_analysis/requirements.txt
python video_analysis/run_analysis.py
```

## Tech

Python · ROS Noetic · OpenAI TTS & Whisper · LLM APIs (OpenRouter) · py-feat · OpenCV · pandas · statsmodels · matplotlib · Slurm (HPC)
