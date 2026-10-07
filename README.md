# robot-2026
[![Build](https://github.com/bear-metal-2046/robot-2026/actions/workflows/build.yml/badge.svg)](https://github.com/bear-metal-2046/robot-2026/actions/workflows/build.yml)

### [Bearricade Mk.II Technical Binder](https://drive.google.com/file/d/1YBlY312kMTiV29boVv6xRt87foDIU9lk/view)

This project contains robot code for 2046's 2026 competition robots, Bearodactyl and Bearricade Mk.II.
* Bearodactyl was an older iteration of our robot. We competed with it at earlier local events, Bonney Lake and Sammamish.
* Bearricade Mk.II is our current competition robot. We competed with it at Auburn, DCMP, Worlds, and offseason events.

![Bearricade](documents/bearricade.jpeg)

## Package Structure
```
└───org.tahomarobotics.robot
    ├───auto       // Autonomous commands and auto chooser
    ├───chassis    // Chassis subsystem
    ├───climber    // Climber subsystem (software-only)
    ├───collector  // Collector subsystem
    ├───hopper     // Hopper subsystem
    ├───indexer    // Indexer subsystem
    ├───shooter    // Shooter subsystem
    ├───sim        // Simulation classes
    ├───util       // Utility classes
    └───vision     // Vision subsystem
```

## Getting Started
After cloning, follow the steps below to set up the project for the first time:
- [ ] Open the repository in 2026 WPILib VS Code
- [ ] Unzip the latest AdvantageScope assets from [the releases page](https://github.com/bear-metal-2046/robot-2026/releases) to the user assets folder

## Essential GradleRIO Commands
| Command Palette | Gradle Command | Description |
| --- | --- | --- |
| WPILib: Build Robot Code | `./gradlew build` | Compiles robot code and runs all tests |
| WPILib: Simulate Robot Code | `./gradlew simulateJava` | Launches robot code in sim window |
| WPILib: Deploy Robot Code | `./gradlew deploy` | Builds and deploys robot code to the roboRIO |
