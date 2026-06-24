# robot-2026
[![Build](https://github.com/bear-metal-2046/robot-2026/actions/workflows/build.yml/badge.svg)](https://github.com/bear-metal-2046/robot-2026/actions/workflows/build.yml)

This project contains robot code for 2046's 2026 competition robots, Bearodactyl and Bearracade MkII.
* Bearodactyl was an older iteration of our robot. We competed with it at earlier local events, Bonney Lake and Sammamish.
* Bearracade MKII is our current competition robot. We competed with it at Auburn, DCMP, and Worlds.

![Hindenbearg](documents/hindenbearg.jpeg)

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
- [ ] Download and install Eclipse Temurin JDK 17
- [ ] Open the repository in 2026 WPILib VS Code
- [ ] Unzip the latest AdvantageScope assets from [the releases page](https://github.com/bear-metal-2046/robot-2026/releases) to the user assets folder

## Essential GradleRIO Commands
| Command Palette | Gradle Command | Description |
| --- | --- | --- |
| WPILib: Build Robot Code | `./gradlew build` | Compiles robot code and runs all tests |
| WPILib: Simulate Robot Code | `./gradlew simulateJava` | Launches robot code in sim window |
| WPILib: Deploy Robot Code | `./gradlew deploy` | Builds and deploys robot code to the roboRIO |

## Workflow
- Run `git pull origin main` to make sure your branch is up to date with `origin/main`
- In the repository in GitHub, open the **Issues** tab and find a open story that you want to contribute to
- Click on the story to open it, then under **Assignees** at the top-right click **Assign yourself**
- Scroll down and under **Development** click **Create a branch**, then click the **Create branch** button
- Either paste the given commands into your IDE’s terminal opened to the correct folder or fetch and checkout with your IDE’s GUI
- To successfully complete the issue, write code with correct conventions, reference documentation, and test in simulation and hardware
- "Commit early, commit often" — Git proverb
- To document your progress or request to merge to `main` after your code has been thoroughly tested, open the repository on GitHub and create a pull request either by clicking the yellow banner saying **Compare & Pull Request** or navigating to the **Pull requests** tab, clicking the green **New** button, selecting your branch as the branch to compare, and clicking the green **Create pull request** button
- Complete the pull request description template with detailed responses
- On the right, under **Reviewers**, request reviews from leads, mentors, or other experienced members
- Under **Assignees** click **assign yourself**
- Under **Labels**, select the labels to match the story
- Scroll to the bottom and review your changes under **Files changed** to catch accidental changes and double check for correct conventions
- Click **Create pull request** or alternatively open the dropdown and select **Create draft pull request** if the branch is not ready to merge
- The CI will automatically check your pull request description, build your code, and verify code quality. Changes will **not** be merged unless all five checks pass.