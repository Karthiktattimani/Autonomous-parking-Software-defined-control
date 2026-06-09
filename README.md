PROJECT SETUP & RUN GUIDE

========================
WINDOWS (PowerShell) SETUP - FOLLOW THIS FIRST
==============================================

1. Prerequisites:

Project type:
- Backend: Python + FastAPI + Uvicorn
- Frontend: HTML + CSS + JavaScript
- Main entry point: `main.py`
- Run target: `main:app`

Install these first on a new Windows PC:
- Python 3.13.x
- A web browser such as Chrome, Edge, or Firefox

No Node.js, Java, Docker, database, or extra compiler is required.

Detected Python dependencies:
- fastapi==0.135.3
- uvicorn==0.44.0
- websockets==16.0

Other supporting packages will be installed automatically by pip.

Detected environment/config files:
- No `.env` file
- No environment variables used in code
- No `requirements.txt`
- No `package.json`
- No `pyproject.toml`

IMPORTANT:
- This project folder may contain an old `.venv` from another computer.
- To avoid setup errors, this guide creates a NEW environment named `parking_env`.
- Use `parking_env` exactly as written below.

2. Step-by-step setup using Windows PowerShell ONLY

Open Windows PowerShell in the project folder.

If you are not inside the project folder yet:

RUN THIS IN POWERSHELL
>>> cd "C:\path\to\your\project"

Create a fresh virtual environment:

RUN THIS IN POWERSHELL
>>> python -m venv parking_env

Allow activation for this PowerShell session only:

RUN THIS IN POWERSHELL
>>> Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass

Activate the environment:

RUN THIS IN POWERSHELL
>>> .\parking_env\Scripts\Activate.ps1

Upgrade pip:

RUN THIS IN POWERSHELL
>>> python -m pip install --upgrade pip

Install the project dependencies:

RUN THIS IN POWERSHELL
>>> python -m pip install fastapi==0.135.3 uvicorn==0.44.0 websockets==16.0

Run the project:

RUN THIS IN POWERSHELL
>>> python -m uvicorn main:app --reload

Open this in your browser:

RUN THIS IN BROWSER
>>> http://127.0.0.1:8000

What you should see:
- The FastAPI server starts in PowerShell
- The browser opens the parking simulator
- The frontend connects to the backend automatically

3. If PowerShell activation still fails

You can run the project without activating the environment:

RUN THIS IN POWERSHELL
>>> .\parking_env\Scripts\python.exe -m pip install --upgrade pip
>>> .\parking_env\Scripts\python.exe -m pip install fastapi==0.135.3 uvicorn==0.44.0 websockets==16.0
>>> .\parking_env\Scripts\python.exe -m uvicorn main:app --reload

========================
LINUX / MAC SETUP (AFTER WINDOWS)
=================================

1. Equivalent steps for Linux/Mac

Install first:
- Python 3.13.x if available
- A browser such as Chrome, Firefox, or Safari

Create a fresh virtual environment:

RUN THIS IN TERMINAL
>>> python3 -m venv parking_env

Activate the environment:

RUN THIS IN TERMINAL
>>> source parking_env/bin/activate

Upgrade pip:

RUN THIS IN TERMINAL
>>> python3 -m pip install --upgrade pip

Install the project dependencies:

RUN THIS IN TERMINAL
>>> python3 -m pip install fastapi==0.135.3 uvicorn==0.44.0 websockets==16.0

Run the project:

RUN THIS IN TERMINAL
>>> python3 -m uvicorn main:app --reload

Open this in your browser:

RUN THIS IN BROWSER
>>> http://127.0.0.1:8000

========================
FILES SAFE TO REMOVE
====================

Already removed from this project:
- `video_frames/`
- `__pycache__/`
- `backend/__pycache__/`
- most `*.pyc` cache files

Still safe to remove if present:
- `.venv/`
  This is an old local virtual environment and is not needed.
  If Windows says it is locked, close all Python terminals and delete it later.

Do NOT remove:
- `README_Code.md`
- `README_System.md`
- `main.py`
- `backend/`
- `frontend/`
- `run_instructions.txt`

========================
TROUBLESHOOTING
===============

- Error: `python is not recognized`
  Fix:
  Install Python and enable "Add Python to PATH" during installation.

- Error: `running scripts is disabled on this system`
  Fix:

  RUN THIS IN POWERSHELL
  >>> Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
  >>> .\parking_env\Scripts\Activate.ps1

- Error: `Unable to copy venvlauncher.exe` while creating `.venv`
  Cause:
  There is already an old `.venv` in the project.

  Fix:
  Do NOT use `.venv` for this project.
  Use the environment name from this guide instead:

  RUN THIS IN POWERSHELL
  >>> python -m venv parking_env

- Error: `No module named fastapi` or `No module named uvicorn`
  Fix:

  RUN THIS IN POWERSHELL
  >>> python -m pip install fastapi==0.135.3 uvicorn==0.44.0 websockets==16.0

- Error: port 8000 is already in use
  Fix:

  RUN THIS IN POWERSHELL
  >>> python -m uvicorn main:app --reload --port 8001

  Then open:
  >>> http://127.0.0.1:8001

- Error: old `.venv` folder cannot be deleted
  Fix:
  Close VS Code terminals, stop any running Python process, then delete `.venv`.
  This does not affect the new `parking_env` environment.

- Error: the browser opens but the app does not respond
  Check:
  - the terminal is still running
  - you opened the correct URL
  - you started the app with `python -m uvicorn main:app --reload`

NOTE ABOUT COMMAND HIGHLIGHTING
===============================

Text files cannot reliably store real colors across all computers.
To make commands easy to identify, every command in this file is marked with:
- `RUN THIS IN POWERSHELL`
- `RUN THIS IN TERMINAL`
- `>>>`
