# Autonomous Parking Simulator - System README

## OVERVIEW OF THIS FILE

- Setup instructions for Windows, Linux, and macOS
- Software requirements and Python dependencies
- How to create the environment and run the app
- Troubleshooting notes for common startup issues

## Purpose

This file explains how to set up and run the project environment.

The project is a Python web application with:

- Backend: FastAPI
- ASGI server: Uvicorn
- Frontend: static HTML, CSS, and JavaScript served by FastAPI

## Project Summary

- Primary language: Python
- Frontend languages: HTML, CSS, JavaScript
- Main entry point: `main.py`
- App object: `main:app`
- Main run command: `uvicorn main:app --reload`

## Environment Requirements

### Required software

- Python 3.10 or newer
- `pip`
- A modern web browser

### Tested environment in this project folder

- Python 3.13.1
- FastAPI 0.135.3
- Uvicorn 0.44.0
- WebSocket support through Uvicorn standard extras / `websockets`

## Dependencies

The project now uses `requirements.txt` for Python dependency installation.

Direct runtime dependencies:

- `fastapi==0.135.3`
- `uvicorn[standard]==0.44.0`

Notes:

- There is no `package.json`; the frontend does not use Node.js.
- There is no database, Docker setup, or external service dependency in this repository.

## Recommended Setup

Use a local virtual environment. For a new machine, create a fresh `.venv` in the project root instead of relying on an existing local environment folder.

### Windows PowerShell

```powershell
python -m venv .venv
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
uvicorn main:app --reload
```

### Linux / macOS

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
uvicorn main:app --reload
```

## What Starts When You Run It

Running `uvicorn main:app --reload` does the following:

- Imports `app` from `main.py`
- Loads the FastAPI application from `backend/server.py`
- Serves the frontend at `http://127.0.0.1:8000/`
- Opens a WebSocket endpoint at `/ws`

## Folder Notes

Relevant folders:

- `backend/`: simulation logic, planner, controller, vehicle model
- `frontend/`: browser UI files
- `.venv/` or `parking_env/`: local virtual environments
- `__pycache__/`: generated Python cache files

## New PC Setup Checklist

1. Install Python 3.10 or newer.
2. Open PowerShell or a terminal in the project root.
3. Create and activate a virtual environment.
4. Install dependencies from `requirements.txt`.
5. Start the server with `uvicorn main:app --reload`.
6. Open `http://127.0.0.1:8000/` in a browser.

## Troubleshooting

### `uvicorn` is not recognized

Activate the virtual environment first, then run:

```powershell
pip install -r requirements.txt
```

### PowerShell blocks script execution

Run:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
```

Then activate the environment again.

### The page opens but the simulator does not respond

Check:

- The Uvicorn server is still running
- The browser console does not show a failed WebSocket connection
- `http://127.0.0.1:8000/ws` is reachable through the app server

### Static files do not update after changes

Use the documented command with `--reload`, then refresh the browser. The backend also disables caching for `/` and `/static/...`.
