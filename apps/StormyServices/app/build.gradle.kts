plugins {
    alias(libs.plugins.android.application)
}

android {
    namespace = "au.edu.usc.stormyservices"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "au.edu.usc.stormyservices"
        minSdk = 22
        targetSdk = 22   // Android 5.1.1 head; keeps old-style install-time permissions
        versionCode = 5
        versionName = "0.5"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }

    lint {
        abortOnError = false
        checkReleaseBuilds = false
    }
}
