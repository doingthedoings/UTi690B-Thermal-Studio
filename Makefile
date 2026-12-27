CC      ?= gcc
CFLAGS  ?= -O3 -march=native -ffast-math -shared -fPIC
LDFLAGS ?= -lm
TARGET  := libthermal_enhance.so

.PHONY: all run install-desktop clean

all: $(TARGET)

$(TARGET): thermal_enhance.c
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

run: $(TARGET)
	python3 ./uti690b_studio.py

install-desktop: $(TARGET)
	@mkdir -p "$(HOME)/.local/bin" "$(HOME)/.local/share/applications" "$(HOME)/.local/share/icons/hicolor/scalable/apps"
	@cp assets/uti690b-studio.svg "$(HOME)/.local/share/icons/hicolor/scalable/apps/uti690b-studio.svg"
	@printf '#!/usr/bin/env bash\nset -euo pipefail\nexec python3 "%s/uti690b_studio.py" "$$@"\n' "$(CURDIR)" > "$(HOME)/.local/bin/uti690b-studio"
	@chmod +x "$(HOME)/.local/bin/uti690b-studio"
	@printf '[Desktop Entry]\nVersion=1.0\nType=Application\nName=UTi690B Thermal Studio\nComment=Live 16-bit radiometric thermal viewer, optical deconvolution & thermal oscilloscope\nExec=%s/.local/bin/uti690b-studio\nIcon=uti690b-studio\nTerminal=false\nCategories=Science;Engineering;Utility;Graphics;\nStartupWMClass=uti690b-studio\n' "$(HOME)" > "$(HOME)/.local/share/applications/uti690b-studio.desktop"
	@command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$(HOME)/.local/share/applications" || true
	@echo "Installed launcher to $(HOME)/.local/bin/uti690b-studio and desktop menu entry."

clean:
	rm -f $(TARGET)
