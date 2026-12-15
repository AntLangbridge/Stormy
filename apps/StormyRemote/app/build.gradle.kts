plugins {
    alias(libs.plugins.android.application)
}

android {
    namespace = "au.edu.usc.stormyremote"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "au.edu.usc.stormyremote"
        minSdk = 22
        targetSdk = 37
        versionCode = 4
        versionName = "1.3"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
}

