# 3DS Groundside

Groundside operator tooling for 3DS autonomy.

## Layout

```text
3ds_groundside/
├── src/           # Python package (import src.*)
├── tests/
├── pyproject.toml
└── warg.toml
```

## Modules

- `src/image_stitcher/`: builds an orthomosaic map from drone photos. See
  [its README](src/image_stitcher/README.md).
- `src/survey_executive/`: runs a whole survey (plan, dispatch, coverage,
  reshoot). See [its README](src/survey_executive/README.md).

## Preflight panel

Run `warg run 3ds_groundside preflight` and open
[localhost:8080](http://localhost:8080). Enter the drone's rosbridge URL
(for example, `ws://192.168.1.10:9090`) and select **Connect**. Keep the
panel open so it can reply to drone heartbeats. Once the flight controller
reports that the vehicle is armed, the panel shows **IN FLIGHT**.

## Commands

```bash
warg run 3ds_groundside setup
warg run 3ds_groundside test
warg run 3ds_groundside lint
```
