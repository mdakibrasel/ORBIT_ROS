# Implemented and Proposed Features

## Implemented

### Navigation

- Point, room and object navigation
- Return to start
- House tour and room patrol
- Look toward objects and points
- Safe home return

### Perception

- Live pose
- Map-based 61-degree view
- Five-direction obstacle scan
- Sonar reading
- Live Webots camera image
- Visible-object search
- Room snapshots

### Cleaning

- Vacuum and mop modes
- One-pass, directional, room and house cleaning
- Corner cleaning
- Coverage estimates
- Pause and resume

### Safety and recovery

- Typed argument validation
- House, furniture and no-go-zone guard
- Bump tracking
- Stop latch
- Connection-loss error handling
- Independent task verification

### Planning and memory

- Ordered plan validation and execution
- Plan previews
- Episodic and semantic memory
- Task memory retrieval
- Before/after pose evidence in MetaTool step traces
- Structured task certificates in MetaTool results
- Advisory specialist-agent coordination
- Structured scene graphs with observed/inferred/unknown sections
- Reproducible JSON experiment manifests and trial records

### Research and evidence

- Live benchmark output
- Camera framing
- MCP and benchmark traces
- JSON, Markdown and CSV evidence
- GitHub, arXiv and Crossref search
- Task, spatial and replay evidence exports
- Strict evidence provenance validation

## Proposed future work

### Physical robot integration

- Battery telemetry
- Joint temperature and motor-load telemetry
- Physical speaker and microphone integration
- Physical NAO controller adapter

### Perception

- Reliable object recognition on the live robot
- Person detection and tracking
- Speaker-independent human following
- Dynamic obstacle tracking
- SLAM-based localization

### Human interaction

- Spoken confirmation and status output
- Multilingual speech synthesis
- Gesture recognition
- Social-distance behaviors
- Human-approach and leave behaviors

### Research infrastructure

- Cross-simulator benchmark comparison
- Statistical confidence intervals
- Automated experiment manifests
- Reproducible seed and provider configuration
- PubMed and Semantic Scholar connectors

## Not yet claimed

The following are not implemented by the current Webots system:

- Physical battery or temperature readings
- Reliable image recognition (the optional YOLO model named 2 of 8 furniture items in the live test of 8 December 2026)
- Real person-following
- Native NAOqi speech hardware
- Guaranteed real-time human tracking
