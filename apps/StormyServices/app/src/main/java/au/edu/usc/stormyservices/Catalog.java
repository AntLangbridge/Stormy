package au.edu.usc.stormyservices;

/**
 * The UBTECH packages on Stormy's head (Cruzr, Android 5.1.1), checked 2026-12-15, grouped by how safe
 * they are to switch off. "Disable" uses "pm hide": the app stays installed but Android treats it as
 * absent (it stops, cannot start, and stays off after a reboot) until "pm unhide".
 */
final class Catalog {

    enum Group {
        VOICE("Voice, face & social", "Ticked by default. These make Stormy wake, talk and greet on its own.", true, false),
        OPTIONAL("Helpers (optional)", "Probably safe to switch off, but other UBTECH parts may lean on them. Try one at a time.", false, false),
        CLOUD("Cloud & remote management", "Switching these off stops CBIS remote installs, remote config and UBTECH updates. adb over Wi-Fi still works.", false, false),
        KEEP("Always kept on", "Needed for the base, motors, charging, the home screen or recovery. This app never switches them off.", false, true);

        final String title, note;
        final boolean tickedByDefault, locked;
        Group(String title, String note, boolean tickedByDefault, boolean locked) {
            this.title = title; this.note = note; this.tickedByDefault = tickedByDefault; this.locked = locked;
        }
    }

    static final class Pkg {
        final String pkg, name, note;
        final Group group;
        Pkg(Group group, String pkg, String name, String note) {
            this.group = group; this.pkg = pkg; this.name = name; this.note = note;
        }
    }

    static final Pkg[] ALL = {
        // ---- voice, face, social: the behaviour Ant wants gone
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.visualwakeup", "Vision Wakeup", "Face detection that wakes the robot and speaks a wake reply."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.greet", "Greet", "Idle \"leisure\" greeting and human-detect greetings."),
        new Pkg(Group.VOICE, "com.ubtrobot.skill.launcher", "Skill launcher", "Wake-word handling and launching voice skills."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.behavior", "Voice assistant", "The corner helper face and voice prompts."),
        new Pkg(Group.VOICE, "com.ubtrobot.service.speech", "Speech service", "UBTECH wake word, ASR and TTS plumbing."),
        new Pkg(Group.VOICE, "com.ubtrobot.service.emotion", "Emotion service", "Facial expression engine."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.launcher", "Emotion face", "Full-screen emotion face app (not the home screen)."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.dance", "Dance", "Dance routines."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.videocall", "Video call", "UBTECH video call."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.user.v3", "User manager", "Face/user registration."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.mediamanager", "Media manager", "UBTECH media playback."),
        new Pkg(Group.VOICE, "com.ubtrobot.analytics.service", "Analytics", "Usage statistics."),
        new Pkg(Group.VOICE, "com.ubtechinc.cruzr.gdpr", "Clause / GDPR", "Terms screen."),

        // ---- optional helpers
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.cruzrsysservice", "System service", "Owns the idle leisure timer; may also show system prompts."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.visual", "Visual service", "Owns the head camera. Stormy Functions borrows the camera from it; without it the app opens the camera directly."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.config", "System config", "Settings store other UBTECH apps read."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.timer", "Timer service", "Scheduled tasks."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.geoservice", "Geo service", "Location."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.backwork", "Back work", "Background jobs (purpose unclear)."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.apirunner", "API runner", "Runs UBTECH SDK apps; Stormy Functions' power/helper calls may use it."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzrrosexceptionstats", "Fault stats", "Logs ROS/base faults."),
        new Pkg(Group.OPTIONAL, "com.ubtechinc.cruzr.doctor", "Doctor", "Self-check / diagnostics."),

        // ---- cloud & remote management
        new Pkg(Group.CLOUD, "com.ubtechinc.cruzr.cruzrcloud", "Cruzr cloud", "CBIS connection."),
        new Pkg(Group.CLOUD, "ubtechinc.com.dispatcher", "MQTT dispatcher", "CBIS remote commands."),
        new Pkg(Group.CLOUD, "com.ubtechinc.cruzr.cruzrpackageinstaller", "Package installer", "Installs apps pushed from CBIS."),
        new Pkg(Group.CLOUD, "com.ubtrobot.upgrade", "Upgrade", "UBTECH firmware/app upgrades."),
        new Pkg(Group.CLOUD, "com.ubtrobot.service.upgrade", "Upgrade service", "UBTECH upgrade service."),
        new Pkg(Group.CLOUD, "com.ubtrobot.syncservice", "Sync service", "Cloud sync."),

        // ---- never touched
        new Pkg(Group.KEEP, "com.ubtechinc.cruzr.coreservices", "Core services", "Persistent bridge to the base."),
        new Pkg(Group.KEEP, "com.ubtrobot.service.parts", "Parts control", "Persistent: motors, arms, head."),
        new Pkg(Group.KEEP, "com.ubtrobot.master", "Master", "Persistent UBTECH system hub (SDK)."),
        new Pkg(Group.KEEP, "com.ubtechinc.cruzr.map", "Navigation (map)", "Persistent navigation/map service."),
        new Pkg(Group.KEEP, "com.ubtechinc.cruzr.navigation", "Navigation compat", "Navigation API."),
        new Pkg(Group.KEEP, "com.ubtechinc.cruzrpowersettings", "Power", "Charging, docking, low-battery shutdown."),
        new Pkg(Group.KEEP, "com.ubtechinc.cruzr.mini.launcher", "Home screen", "The head's home launcher."),
        new Pkg(Group.KEEP, "com.ubtechinc.settings", "Settings", "Wi-Fi and system settings."),
        new Pkg(Group.KEEP, "com.ubtechinc.cruzr.pccontrolstub", "PC control", "Has power-off and boot handlers."),
        new Pkg(Group.KEEP, "com.ubtrobot.resources", "Factory resources", "Shared assets."),
    };

    private Catalog() { }
}
