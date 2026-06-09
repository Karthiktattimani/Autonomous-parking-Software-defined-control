# Autonomous Parking Simulator - Code README

## OVERVIEW OF THIS FILE

- Project logic explanation
- File and module responsibilities
- Request, simulation, and rendering flow
- How the parking system works internally

## Purpose

This file explains how the codebase is organized and how the simulator works.

## Stack Overview

- Backend language: Python
- Backend framework: FastAPI
- Frontend: vanilla HTML, CSS, and JavaScript
- Communication: WebSocket
- Simulation model: low-speed bicycle kinematic model

## Main Entry Point

The application entry point is `main.py`:

```python
from backend.server import app
```

This exposes the FastAPI app object used by Uvicorn:

```text
uvicorn main:app --reload
```

## High-Level Behavior

The simulator performs these steps:

1. Serve the frontend page from FastAPI.
2. Open a WebSocket connection between browser and backend.
3. Generate a parking lot layout for the selected parking type.
4. Find empty slots and sort them by distance to the vehicle.
5. Try to build a valid path for the nearest candidate slot.
6. Follow the selected waypoint path with steering and speed control.
7. Update vehicle motion every simulation frame.
8. Send the current state back to the browser for rendering.
9. Run a short refinement path if final alignment is still needed.
10. Mark the result as parked when the car is inside the slot, aligned, stopped, and collision free.

## Repository Structure

```text
backend/
  controller.py
  parking.py
  planner.py
  server.py
  vehicle.py
frontend/
  canvas.js
  index.html
  script.js
  style.css
main.py
README_System.md
README_Code.md

```

## Backend Modules

### `backend/server.py`

Main application module.

Responsibilities:

- Creates the FastAPI app
- Serves `frontend/index.html` at `/`
- Mounts `/static` for CSS and JavaScript assets
- Accepts WebSocket connections at `/ws`
- Handles `start` and `reset` actions from the browser
- Runs the simulation loop at about 30 FPS
- Sends JSON state updates to the frontend

Important runtime state managed here:

- Current `Vehicle`
- Current `PathFollower`
- Generated parking slots
- Selected slot
- Planned path points
- Simulation status such as `ready`, `running`, or `parked`

### `backend/planner.py`

Path planning module.

Responsibilities:

- Generates parking paths for:
  - parallel forward
  - parallel reverse
  - perpendicular forward
  - perpendicular reverse
  - angled forward
  - angled reverse
- Sorts empty slots by distance
- Validates candidate paths against world bounds and occupied slots
- Generates a refinement path for final alignment when needed

Planning style used in this project:

- waypoint-based motion planning
- staged approach, turn, straighten, and stop segments
- search-based fallback for cases where a direct recipe is not valid

### `backend/controller.py`

Path tracking and parking evaluation logic.

Responsibilities:

- Tracks the active waypoint sequence
- Computes steering and speed targets
- Handles direction changes and stop points
- Reports phase and telemetry
- Checks parking completion conditions

The controller uses:

- lookahead waypoint targeting
- proportional steering correction
- braking logic near stop points and the goal

### `backend/vehicle.py`

Vehicle dynamics module.

Responsibilities:

- Defines the vehicle state and dimensions
- Applies steering-rate and acceleration limits
- Integrates motion using a bicycle kinematic model
- Resets the vehicle to its starting pose

The vehicle starts from constants defined in `backend/parking.py`.

### `backend/parking.py`

Parking-lot layout module.

Responsibilities:

- Defines world and canvas scale constants
- Generates slot geometry for each parking type
- Places top and bottom parking rows
- Marks random occupied and empty slots
- Stores occupant geometry for collision checks and drawing

## Frontend Files

### `frontend/index.html`

Defines the simulator page layout:

- parking type selector
- parking mode selector
- start and reset buttons
- status panel
- canvas area

### `frontend/script.js`

Frontend control and networking logic.

Responsibilities:

- Opens the WebSocket connection
- Sends `start` and `reset` messages
- Receives backend state updates
- Updates status text and telemetry values
- Smoothly interpolates vehicle rendering between backend updates

### `frontend/canvas.js`

Canvas rendering module.

Responsibilities:

- Draws the road and background
- Draws parking slots and occupied parked vehicles
- Draws the generated path
- Draws the current target point
- Draws the ego vehicle

### `frontend/style.css`

Styles the dashboard, controls, and responsive layout.

## Browser-to-Backend Message Flow

### Frontend to backend

The browser sends JSON messages through WebSocket:

```json
{"action":"start","type":"parallel","mode":"forward"}
```

```json
{"action":"reset","type":"angled","mode":"reverse"}
```

### Backend to frontend

The backend sends state payloads containing:

- `vehicle`
- `slots`
- `path`
- `status`
- `telemetry`

Important telemetry fields:

- `parkingType`
- `mode`
- `phase`
- `selectedSlot`
- `gear`
- `insideSlot`
- `aligned`
- `stopped`
- `parked`

## Supported Parking Modes

Parking types:

- `parallel`
- `perpendicular`
- `angled`

Parking directions:

- `forward`
- `reverse`

## Key Logic Details

### Slot selection

The planner first filters empty slots, then sorts them by Euclidean distance from the current vehicle position.

### Path generation

The backend attempts to generate a valid path for the nearest candidate slot. If one slot fails, it tries the next empty slot.

### Path following

`PathFollower` advances through waypoints, chooses a lookahead target, and commands steering and speed while respecting vehicle limits.

### Parking success condition

`evaluate_parking()` marks the result as parked only when all of these are true:

- vehicle corners are inside the selected slot
- heading is aligned with the slot
- vehicle speed is near zero
- no collision is detected with occupied slots

### Refinement phase

If the main path ends close to the slot but final centering or heading still needs adjustment, `plan_refinement_path()` creates a short correction maneuver.

## Main Runtime Sequence

1. `main.py` exposes the FastAPI app.
2. `backend/server.py` serves the frontend.
3. The frontend connects to `/ws`.
4. A reset generates a fresh random slot layout for the selected parking type.
5. A start command triggers slot selection and path planning.
6. `PathFollower.step()` produces control targets.
7. `Vehicle.update()` advances the car state.
8. The backend sends the new state to the browser.
9. `frontend/script.js` updates UI state.
10. `frontend/canvas.js` redraws the scene.

## Constraints and Limitations

- This is a 2D simulator, not a real vehicle integration.
- Slot occupancy is randomized on reset.
- There is no database, authentication layer, or persistent storage.
- There is no automated test suite in the current repository.
- There is no frontend build system; all frontend files are served directly.
