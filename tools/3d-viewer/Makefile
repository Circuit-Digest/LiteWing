# LiteWing 3D board viewer build targets.
# Run `make build BOARD=LieWingV2.6.C` to rebuild a single hardware version,
# or `make build` to rebuild every ready board and refresh the catalog.
#
# Python needs the packages in requirements.txt; override with e.g.
#   make build PYTHON=/path/to/venv/bin/python

PYTHON ?= python3
NODE ?= node
BOARD ?=
BUILD_ARGS = $(if $(BOARD),--board "$(BOARD)",)

.PHONY: build viewer viewer-all catalog data textures bundle test test-e2e clean help

help:
	@echo "Targets:"
	@echo "  build [BOARD=<folder>]      Full rebuild (data + bundle + package + catalog)"
	@echo "  viewer [BOARD=<folder>]     Package one board viewer (requires BOARD if multiple)"
	@echo "  viewer-all                  Package every ready board viewer + catalog"
	@echo "  catalog                     Regenerate hardware/index.html from built manifests"
	@echo "  data [BOARD=<folder>]       Assemble and validate board data into .cache/"
	@echo "  textures [BOARD=<folder>]   Re-render Gerber textures from scratch"
	@echo "  bundle                      Bundle src/viewer into the classic app.js"
	@echo "  test                        Run pipeline/schema/offline unit tests"
	@echo "  test-e2e                    Run headless Firefox WebDriver interaction suite"
	@echo "  clean                       Remove build cache and local test artifacts"
	@echo ""
	@echo "Environment: PYTHON=$(PYTHON) NODE=$(NODE)$(if $(BOARD), BOARD=$(BOARD),)"

build:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py build $(BUILD_ARGS)

viewer:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py viewer $(BUILD_ARGS)

viewer-all:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py viewer-all $(BUILD_ARGS)

catalog:
	PYTHON="$(PYTHON)" "$(PYTHON)" tools/build.py catalog

data:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py data $(BUILD_ARGS)

textures:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py textures $(BUILD_ARGS)

bundle:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tools/build.py bundle

test:
	PYTHON="$(PYTHON)" "$(PYTHON)" tools/build.py test

test-e2e:
	PYTHON="$(PYTHON)" NODE="$(NODE)" "$(PYTHON)" tests/e2e_interactions.py $(if $(BOARD),--board "$(BOARD)",)

clean:
	PYTHON="$(PYTHON)" "$(PYTHON)" tools/build.py clean
