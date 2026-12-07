# Bot 1 robot configurations (21514-D-RC)

Hardware configuration files pulled from the Control Hub's `/sdcard/FIRST/` over ADB on
2026-12-06. They are byte-for-byte copies (checksums matched on pull).

| File | Saved on robot | Notes |
| --- | --- | --- |
| `21514Bot1ConfigBackup19Nov26.xml` | 2026-11-19 09:29 | **Active on the robot when pulled.** No webcam entry. |
| `21514Bot1Configuration.xml` | 2026-11-19 09:35 | Newest file. Same as the active one plus `Webcam 1` (serial 06787AAF). |
| `21514Bot1ConfigurationBackup.xml` | 2026-11-14 11:51 | Identical to `21514Bot1ConfigBackup19Nov26.xml`. |
| `21514Bot1ConfigurationSave.xml` | 2026-10-31 10:54 | Older: lacks `topTransferSensor`, `flowerBarServo` and `colorSensor2`. |

These are a backup only. Nothing in the build reads this folder, so editing a file here does not
change the robot.

## Re-pulling

```sh
adb connect 192.168.43.1:5555
adb pull -a /sdcard/FIRST/21514Bot1Configuration.xml robot-config/bot1/
```

The active configuration name is in the app's preferences:

```sh
adb shell 'run-as com.qualcomm.ftcrobotcontroller cat shared_prefs/com.qualcomm.ftcrobotcontroller_preferences.xml' | grep pref_hardware_config_filename
```

## Restoring

```sh
adb push robot-config/bot1/21514Bot1Configuration.xml /sdcard/FIRST/
```

Then pick it under Configure Robot on the Driver Station and activate it.
