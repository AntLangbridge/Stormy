plugins {
    alias(libs.plugins.android.application)
}

android {
    namespace = "au.edu.usc.stormyjointtest"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "au.edu.usc.stormyjointtest"
        minSdk = 22
        targetSdk = 22   // Android 5.1.1 head
        versionCode = 4
        versionName = "0.4"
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
