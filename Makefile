# AERIS (Anti-Drone-System) helper Makefile — Phone-as-UAV bonus + test targets
# Note: core AERIS stays 100% pure Python stdlib; `make app` / `make app-install`
# build and install the optional Android Kotlin companion APK from `android_app/`.

PYTHON ?= python3
APP_DIR := android_app
WRAPPER_JAR := $(APP_DIR)/gradle/wrapper/gradle-wrapper.jar
WRAPPER_URL := https://raw.githubusercontent.com/gradle/gradle/v8.7.0/gradle/wrapper/gradle-wrapper.jar
APK_DEBUG := $(APP_DIR)/app/build/outputs/apk/debug/app-debug.apk
ADB ?= adb
WS_PORT ?= 8766
PORT ?= 8765
PHONE_NAME ?= Mustafa's S21
PHONE_TOKEN ?= demo123
ACT ?= replay

.PHONY: test phone-test phone-live app-wrapper app app-install usb-reverse usb-reverse-clear

test:
	$(PYTHON) -B -m unittest discover -s tests
	node tests/test_minimap.cjs

phone-test:
	$(PYTHON) -B -m unittest -v tests/test_phone_bridge.py

# Bootstrap pinned Gradle 8.7 wrapper jar once on the developer machine (no sudo)
app-wrapper:
	@if [ ! -f "$(WRAPPER_JAR)" ]; then \
		echo "Fetching pinned Gradle 8.7 wrapper jar -> $(WRAPPER_JAR)..."; \
		mkdir -p "$(dir $(WRAPPER_JAR))"; \
		if command -v curl >/dev/null 2>&1; then \
			curl -fsSL "$(WRAPPER_URL)" -o "$(WRAPPER_JAR)"; \
		elif command -v wget >/dev/null 2>&1; then \
			wget -qO "$(WRAPPER_JAR)" "$(WRAPPER_URL)"; \
		else \
			echo "ERROR: install curl or wget to fetch gradle-wrapper.jar" >&2; exit 1; \
		fi; \
	fi

app: app-wrapper
	@SDK_DIR="$${ANDROID_HOME:-$$ANDROID_SDK_ROOT}"; \
	if [ -z "$$SDK_DIR" ] || [ ! -d "$$SDK_DIR" ]; then \
		if [ -d "$$HOME/Android/Sdk" ]; then SDK_DIR="$$HOME/Android/Sdk"; \
		elif [ -d "/opt/android-sdk" ]; then SDK_DIR="/opt/android-sdk"; \
		else \
			echo "ERROR: Android SDK directory not found (checked ANDROID_HOME, $$HOME/Android/Sdk, /opt/android-sdk)." >&2; \
			echo "Install Android SDK command-line tools into $$HOME/Android/Sdk (see docs/bonus_phone.md)." >&2; \
			exit 1; \
		fi; \
	fi; \
	echo "Using ANDROID_HOME=$$SDK_DIR"; \
	ANDROID_HOME="$$SDK_DIR" ANDROID_SDK_ROOT="$$SDK_DIR" sh -c 'cd "$(APP_DIR)" && ./gradlew assembleDebug'
	@echo "Built APK: $(APK_DEBUG)"

app-install:
	@if [ ! -f "$(APK_DEBUG)" ]; then \
		echo "APK not built yet — run 'make app' first." >&2; exit 1; \
	fi
	$(ADB) devices
	$(ADB) install -r "$(APK_DEBUG)"

usb-reverse:
	$(ADB) reverse tcp:$(WS_PORT) tcp:$(WS_PORT)
	$(ADB) reverse --list

usb-reverse-clear:
	$(ADB) reverse --remove tcp:$(WS_PORT) || true

# One-command live 3D Web UI + automatic USB WS & BLE phone connection
phone-live:
	@if command -v uv >/dev/null 2>&1; then \
		uv run --with bleak python run_gui.py --port $(PORT) \
			--phone-transport auto --phone-act $(ACT) \
			--phone-allow-name "$(PHONE_NAME)" --phone-token "$(PHONE_TOKEN)" \
			--phone-ws-port $(WS_PORT); \
	else \
		$(PYTHON) run_gui.py --port $(PORT) \
			--phone-transport auto --phone-act $(ACT) \
			--phone-allow-name "$(PHONE_NAME)" --phone-token "$(PHONE_TOKEN)" \
			--phone-ws-port $(WS_PORT); \
	fi
