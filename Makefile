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

.PHONY: test phone-test app-wrapper app app-install usb-reverse usb-reverse-clear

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
	@if [ -z "$$ANDROID_HOME" ] && [ -z "$$ANDROID_SDK_ROOT" ]; then \
		if [ -d "$$HOME/Android/Sdk" ]; then \
			export ANDROID_HOME="$$HOME/Android/Sdk"; \
			export ANDROID_SDK_ROOT="$$HOME/Android/Sdk"; \
			echo "Using ANDROID_HOME=$$ANDROID_HOME"; \
		else \
			echo "ERROR: Set ANDROID_HOME (e.g. export ANDROID_HOME=$$HOME/Android/Sdk)" >&2; exit 1; \
		fi; \
		cd "$(APP_DIR)" && ./gradlew assembleDebug; \
	else \
		cd "$(APP_DIR)" && ./gradlew assembleDebug; \
	fi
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
