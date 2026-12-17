# מדריך: לבנות TeleOp לבד

בונים בשלבים. בכל שלב מוסיפים קצת קוד, מעלים לרובוט ובודקים. לא עוברים לשלב הבא לפני שהנוכחי עובד.

קובץ חדש: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/MyTeleOp.java`

---

## קודם: איך TeleOp עובד

```
init()       רץ פעם אחת כשלוחצים INIT   -> יוצרים את החלקים של הרובוט
init_loop()  רץ שוב ושוב עד PLAY         -> בחירת ברית
start()      רץ פעם אחת כשלוחצים PLAY    -> מיקום התחלתי
loop()       רץ עשרות פעמים בשנייה       -> ג'ויסטיקים, כפתורים, פקודות
stop()       רץ פעם אחת בסוף             -> עוצרים הכול
```

הכלל הכי חשוב: ב-`loop()` אסור לחכות (`sleep`, `while`). אם הלולאה נתקעת, הרובוט לא מגיב.

---

## שלב 1: OpMode ריק

```java
package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "My TeleOp")
public class MyTeleOp extends OpMode {

    @Override
    public void init() {
    }

    @Override
    public void loop() {
        telemetry.addData("A", gamepad1.a);
        telemetry.update();
    }
}
```

**בדיקה:** "My TeleOp" מופיע ב-Driver Station, ולחיצה על A משנה את `false` ל-`true`.

כש-Android Studio מסמן שם באדום, עומדים עליו ולוחצים `Option+Enter` כדי להוסיף `import`.

---

## שלב 2: נסיעה

משתנים בראש המחלקה:

```java
private Follower follower;
```

ב-`init()`:

```java
follower = Constants.create(hardwareMap);
```

ב-`loop()`:

```java
// forward, strafe (+ is left), turn (+ is counter-clockwise)
follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
follower.update();
```

**בדיקה:** להרים את הרובוט על קובייה, ולבדוק שכל סטיק מסובב את הגלגלים לכיוון הנכון. אם ציר הפוך, משנים את הסימן שלו (`-`).

**תרגיל:** תגרום לכפתור מסוים להוריד את המהירות לחצי כשמחזיקים אותו.

---

## שלב 3: החלקים של הרובוט והפקודות

משתנים:

```java
private Follower follower;
private Intake intake;
private Shooter shooter;
private AprilTagSystem aprilTag;
private HiveLocalizer localizer;
private final AutoAim autoAim = new AutoAim();
private Comands commands;
private HiveColor alliance = HiveColor.RED;
```

ב-`init()`:

```java
follower = Constants.create(hardwareMap);
intake = new Intake(hardwareMap);
shooter = new Shooter(hardwareMap);
CameraCalibrationStore.load();               // before the camera
aprilTag = new AprilTagSystem(hardwareMap);
localizer = new HiveLocalizer(follower);
commands = new Comands(shooter, autoAim, intake, follower, localizer, aprilTag);
```

בחירת ברית והתחלה:

```java
@Override
public void init_loop() {
    if (gamepad1.dpad_left) alliance = HiveColor.RED;
    if (gamepad1.dpad_right) alliance = HiveColor.BLUE;
    telemetry.addData("Alliance", alliance);
    telemetry.update();
}

@Override
public void start() {
    // where the robot really is on the field when you press PLAY
    Pose startPose = new Pose(AutoAimConfig.startX, AutoAimConfig.startY,
            Math.toRadians(AutoAimConfig.startHeadingDeg));
    commands.start(alliance, startPose);
}
```

ב-`loop()` מחליפים את `follower.update();` ב-`commands.update();` (הוא כבר קורא ל-`follower.update()`).

`stop()`:

```java
@Override
public void stop() {
    Scheduler.reset();
    shooter.stopShooter();
    intake.stopIntake();
    aprilTag.stop();
}
```

**בדיקה:** הרובוט נוסע כמו בשלב 2, ואין שגיאה אחרי INIT.

---

## שלב 4: פקודה ראשונה (איסוף)

**פקודה** היא פעולה שיש לה התחלה וסוף. `schedule()` מתחיל אותה, `cancel()` עוצר אותה, ו-`isScheduled()` אומר אם היא פועלת.

משתנה:

```java
private Command collect;
```

ב-`init()`, אחרי שיצרת את `commands`:

```java
collect = commands.collect();
```

ב-`loop()`, לפני `commands.update()`:

```java
// A: intake on / off
if (gamepad1.aWasPressed()) {
    if (collect.isScheduled()) collect.cancel();
    else collect.schedule();
}
```

`aWasPressed()` נכון רק ברגע הלחיצה. `gamepad1.a` נכון כל זמן שמחזיקים.

**בדיקה:** לחיצה על A מדליקה את האסיפה, ועוד לחיצה מכבה.

**תרגיל (בלי להציץ בסוף):** רוורס אינטק על B, שעובד רק כל עוד מחזיקים. רמז: `bWasPressed()` ו-`bWasReleased()`.

---

## שלב 5: ירי

צריך שתי פקודות:

- `shoot()` מסובבת את היורה ומפעילה את האסיפה.
- `openStopper()` נותנת לכדורים להיכנס.

**תרגיל:**
1. כפתור Y מדליק ומכבה את `shoot` (כמו האיסוף).
2. החזקה של right trigger פותחת את הסטופר, **רק אם** היורה פועל ו-`commands.isAtSpeed()` נכון.

תוסיף גם טלמטריה, כדי לראות מה קורה:

```java
telemetry.addData("Target RPM", commands.getTargetRPM());
telemetry.addData("Left RPM", shooter.getVelocityLeft());
telemetry.addData("At speed", commands.isAtSpeed());
```

---

## שלב 6: כיוון אוטומטי

`aim()` מסובבת את הרובוט אל המטרה עד שמבטלים אותה.

**תרגיל:** right bumper, מכוון כל עוד מחזיקים.

**שים לב:** גם `aim` וגם הסטיקים שולחים `follower.manual`. לכן צריך לשלוח את הסטיקים רק כש-`aim` לא פועלת:

```java
if (!aim.isScheduled()) {
    follower.manual(...);
}
```

---

## שלב 7: Field centric (לא חובה)

"קדימה" בסטיק הוא תמיד אותו כיוון במגרש, לא משנה לאן הרובוט פונה. המחלקה כבר קיימת:

```java
private final FieldCentricDrive fieldDrive = new FieldCentricDrive();

// in start():
fieldDrive.setForwardHeading(Math.toRadians(AutoAimConfig.startHeadingDeg));

// in loop(), instead of the manual line from step 2:
DrivePowers drive = fieldDrive.drive(-gamepad1.left_stick_x, gamepad1.left_stick_y,
        gamepad1.right_stick_x, localizer.getPose().heading(), 1.0);
follower.manual(drive.forward(), drive.strafe(), drive.turn());
```

---

## כשמשהו לא עובד

| מה קורה | מה לבדוק |
|---|---|
| קריסה אחרי INIT | שם של מנוע או סרבו בקונפיגורציה. ההודעה ב-Driver Station אומרת איזה |
| הפקודה לא עושה כלום | שכחת `commands.update()` ב-`loop()` |
| הפקודה נדלקת ונכבית לבד | השתמשת ב-`gamepad1.a` במקום `aWasPressed()` |
| האיסוף נעצר כשמתחילים לירות | זה תקין: פקודות שצריכות את אותו חלק מחליפות זו את זו |

---

## פתרון לתרגילים 4 עד 6

תסתכל רק אחרי שניסית.

```java
// fields
private Command collect, reverse, shoot, openStopper, aim;

// init(), after creating commands
collect = commands.collect();
reverse = commands.reverseIntake();
shoot = commands.shoot();
openStopper = commands.openStopper();
aim = commands.aim();

// loop(), before commands.update()

// B (hold): reverse intake
if (gamepad1.bWasPressed()) reverse.schedule();
if (gamepad1.bWasReleased()) reverse.cancel();

// Y: shooter on / off
if (gamepad1.yWasPressed()) {
    if (shoot.isScheduled()) shoot.cancel();
    else shoot.schedule();
}

// Right trigger (hold): open the stopper when the shooter is ready
if (gamepad1.right_trigger > 0.5 && shoot.isScheduled() && commands.isAtSpeed()) {
    openStopper.schedule();
} else if (gamepad1.right_trigger <= 0.5) {
    intake.stopperClose();
}

// Right bumper (hold): aim
if (gamepad1.rightBumperWasPressed()) aim.schedule();
if (gamepad1.rightBumperWasReleased()) aim.cancel();

if (!aim.isScheduled()) {
    follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
}
```
