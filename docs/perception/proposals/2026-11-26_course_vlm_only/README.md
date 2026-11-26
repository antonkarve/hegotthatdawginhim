# Proposal: docs/SPEC.md after the course-VLM-only rule (2026-11-26)

For: all owners (shared file). Proposed by perception (Anton's agent), 2026-11-26. **Agreed by all owners and applied, 2026-11-26.**

**Why.** A rule update allows no cloud VLM other than the course scene-understanding server for scene detection. Perception has removed Gemini from the robot (branch `perception/course-vlm-only`). `docs/SPEC.md` still says external cloud models are allowed. No interface (section 7) changes: `SceneResult.backend` is perception-internal and now only ever `course`.

**Diff.**

```diff
@@ section 6, external services table (line 169)
-| Cloud VLM | Provider API (TODO(perception): Gemini or Claude, chosen in perception P4) | Internet | External cloud models are allowed **(coord.)**. API key from an environment variable, never committed |
+| Cloud VLM | None live | - | Not allowed for scene detection: only the course server may be used live (rule update, 2026-11-26). Offline labelling of training data during development may still use a cloud model. Perception's Gemini backend was removed |
@@ section 5, responsibilities table (line 246)
-| Per-cell scene queries to the course and cloud VLMs | Path planning and motion control (Nav2 or equivalent) | Reporting that alignment is done (`/launch_seq/status`) |
+| Per-cell scene queries to the course VLM | Path planning and motion control (Nav2 or equivalent) | Reporting that alignment is done (`/launch_seq/status`) |
@@ section 5, diagram (line 258)
-                       │  │  ^  └──HTTP──> course VLM (LAN), cloud VLM (internet)
+                       │  │  ^  └──HTTP──> course VLM (LAN)
```

**Other sections.** Launch_seq and mission_nav: if anything of yours calls a cloud model for scene understanding, the same rule applies. Perception has not checked your code.
