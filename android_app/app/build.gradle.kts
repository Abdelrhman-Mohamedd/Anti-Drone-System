plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.aeris.phoneuav"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.aeris.phoneuav"
        minSdk = 26
        targetSdk = 34
        versionCode = 1
        versionName = "1.0-simulated"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }
}

dependencies {
    implementation("androidx.core:core-ktx:1.13.1")
}
