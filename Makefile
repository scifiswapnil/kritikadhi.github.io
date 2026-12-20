# Kritikadhi: common tasks.  Run `make help`.
VENV ?= .venv
PY   := $(VENV)/bin/python
KB   := $(PY) scripts/kb.py
DIFF ?= beginner
# Preview address. 0.0.0.0 makes the preview reachable from other devices on the LAN,
# e.g. http://$(shell hostname).local:8000 via mDNS. Use HOST=127.0.0.1 to keep it local-only.
HOST ?= 0.0.0.0
PORT ?= 8000
# Material for MkDocs prints an end-of-life banner on every run; see README "Toolchain notes".
export NO_MKDOCS_2_WARNING := 1

.PHONY: help setup serve build check new suggest move list clean

help:
	@echo "make setup                        create .venv and install the toolchain"
	@echo "make serve                        live preview on http://<hostname>.local:8000 (HOST=127.0.0.1 for local only)"
	@echo "make build                        regenerate links + build the static site into site/"
	@echo "make check                        validate topic front matter"
	@echo "make suggest T=\"topic\"            where should a topic live?"
	@echo "make new T=\"Title\" AREA=pillar/section [DIFF=intermediate]"
	@echo "make move FROM=old/path TO=new/path   move a topic or folder, keep old URLs"
	@echo "make list                         list all topics"

$(PY):
	python3 -m venv $(VENV)
	$(VENV)/bin/pip install -r requirements.txt

setup: $(PY)

serve: $(PY)
	$(KB) build
	@echo "Preview: http://127.0.0.1:$(PORT)  |  on your network: http://$$(hostname).local:$(PORT)"
	$(VENV)/bin/mkdocs serve --livereload -a $(HOST):$(PORT)

build: $(PY)
	$(KB) build
	$(KB) check
	$(VENV)/bin/mkdocs build --strict

check: $(PY)
	$(KB) check

suggest: $(PY)
	$(KB) suggest "$(T)"

new: $(PY)
	$(KB) new "$(T)" $(if $(AREA),--area $(AREA)) --difficulty $(DIFF)

move: $(PY)
	$(KB) move "$(FROM)" "$(TO)"

list: $(PY)
	$(KB) list

clean:
	rm -rf site
