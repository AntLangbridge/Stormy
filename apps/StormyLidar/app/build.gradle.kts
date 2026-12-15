plugins {
    alias(libs.plugins.android.application)
}

android {
    namespace = "au.edu.usc.stormylidar"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "au.edu.usc.stormylidar"
        minSdk = 22
        targetSdk = 37
        versionCode = 20
        versionName = "0.8.8"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
}
