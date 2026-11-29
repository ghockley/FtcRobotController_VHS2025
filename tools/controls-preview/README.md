# Controls page, laptop preview

The Controls page (which button does what in TeleOp) runs on the Control Hub at http://192.168.43.1:10160
whenever the robot app is running. This preview runs the same page on a laptop with no robot:

    node tools/controls-preview/server.mjs            (then open http://localhost:8791)
    node tools/controls-preview/server.mjs --controls=solo --port=8791 --store=C:\temp\controls.json

- Maps made here are saved to the store file (default `%LOCALAPPDATA%\team3861-controls-preview\store.json`),
  not to a robot. Use Export here and Import on the robot's page to move one over.
- A controller plugged into the laptop lights up its buttons on the page (press any button once first).
- The built-in maps are `TeamCode/src/main/assets/controls/maps/*.json`. Which one a build starts with:
  `gradlew assembleDebug -Pcontrols=solo` (default normal).
