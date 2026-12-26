# SpacecraftNGC hosted demo: the web GUI with the guided tours' runs recorded at build time.
#   docker build -t spacecraft-ngc .
#   docker run -p 8080:8080 spacecraft-ngc        then open http://localhost:8080
# The C++ flight-software target is local-only (it needs the WSL/CMake build); --hosted hides it.
FROM python:3.13-slim

ENV PYTHONUNBUFFERED=1 PYTHONIOENCODING=utf-8 PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1
WORKDIR /srv/ngc

COPY requirements.txt .
RUN pip install -r requirements.txt

COPY spacecraft_ngc ./spacecraft_ngc
COPY main.py README.md ./

# Fly and record every tour run now, so a visitor's tour never waits on a simulation
RUN python -m spacecraft_ngc.web record

RUN useradd --create-home ngc && chown -R ngc /srv/ngc
USER ngc
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=5s CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8080/ngc/hints.json', timeout=4)"
CMD ["python", "-m", "spacecraft_ngc.web", "--hosted", "--host", "0.0.0.0", "--port", "8080", "--no-browser"]
