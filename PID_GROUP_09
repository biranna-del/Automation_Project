#include <Encoder.h>
#include <math.h>

// פיני האנקודר
#define ENCODER_A 2
#define ENCODER_B 3

// פיני המנוע והשליטה בעוצמתו
#define MOTOR_CCW 10
#define MOTOR_CW 11
#define enA 9

// משתני האנקודר
long encoder_count = 0;
float angle_deg = 0;

Encoder myEnc(ENCODER_B, ENCODER_A);

// פרמטרי הבקרה וזווית היעד
float Kp = 0;
float Ki = 0;
float Kd = 0;
float desired_angle = 0;

// שמירת השגיאה הקודמת והשגיאה המצטברת
float previous_error = 0;
float integral = 0;

int motor_pwm_value = 0;
bool active = false;

// משתני זמן לתזמון הבקרה והדפסת המדידות
unsigned long start_time = 0;
unsigned long previous_time = 0;
unsigned long previous_print = 0;


// המרת ספירות האנקודר לזווית במעלות,
// בהתאם ל-440 ספירות בסיבוב מלא.
float tick_to_deg(long tick)
{
    return tick * 360.0 / 440.0;
}


// קריאת מספר הספירות מהאנקודר והמרתן לזווית.
// הזווית הנמדדת משמשת כמשוב לחישוב השגיאה בבקר.
void read_encoder()
{
    encoder_count = myEnc.read();
    angle_deg = tick_to_deg(encoder_count);
}


// קביעת כיוון סיבוב המנוע באמצעות
// שינוי מצבי פיני הדרייבר.
void forward()
{
    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);
}


// הפיכת מצבי פיני הדרייבר לצורך
// סיבוב המנוע בכיוון ההפוך.
void reverse()
{
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, HIGH);
}


// קבלת פרמטרי הבקרה וזווית היעד מהמשתמש.
// הפונקציה בודקת את תקינות הזוויות ומאתחלת
// את משתני הבקרה והזמן לפני תחילת ניסוי חדש.
void get_user_input()
{
    // עצירת המנוע בזמן קבלת קלט חדש
    analogWrite(enA, 0);
    active = false;

    Kp = Serial.parseFloat();
    Ki = Serial.parseFloat();
    Kd = Serial.parseFloat();
    desired_angle = Serial.parseFloat();

    Serial.read();

    // בדיקה שזווית היעד נמצאת בתחום המותר
    if (desired_angle > 15 || desired_angle < -15)
    {
        Serial.println("Invalid desired angle");
        return;
    }

    read_encoder();

    // בדיקה שזווית המטוטלת ההתחלתית בתחום המותר
    if (abs(angle_deg) > 45)
    {
        Serial.println("Invalid initial angle");
        return;
    }

    // איפוס השגיאה המצטברת ואתחול השגיאה הקודמת
    // כדי למנוע השפעה של הניסוי הקודם.
    integral = 0;
    previous_error = desired_angle - angle_deg;

    // אתחול זמני הבקרה והמדידה
    start_time = millis();
    previous_time = start_time;
    previous_print = start_time;

    active = true;
}


// חישוב אות הבקרה לפי שלושת רכיבי בקר PID.
// המשתנה dt מייצג את הזמן בשניות שעבר
// מחישוב הבקרה הקודם.
void PID_control(float dt)
{
    // חישוב השגיאה בין הזווית הרצויה לנמדדת
    float error = desired_angle - angle_deg;

    // צבירת השגיאה לאורך זמן לצמצום
    // שגיאת המצב המתמיד.
    integral = integral + error * dt;

    // חישוב קצב שינוי השגיאה לצורך ריסון התגובה
    float derivative = (error - previous_error) / dt;

    // חישוב אות הבקרה לפי התרומה של כל רכיב
    float control = Kp * error + Ki * integral + Kd * derivative;

    previous_error = error;

    // הגבלת אות הבקרה בהתאם לטווח ערכי ה-PWM
    if (control > 255)
        control = 255;

    if (control < -255)
        control = -255;

    motor_pwm_value = control;
}


// הפעלת המנוע בהתאם לאות הבקרה שהתקבל.
// סימן האות קובע את כיוון הסיבוב וערכו
// המוחלט קובע את ערך ה-PWM.
void motor_control()
{
    if (motor_pwm_value < 0)
        reverse();
    else
        forward();

    analogWrite(enA, abs(motor_pwm_value));
}


// הדפסת הזמן מתחילת הניסוי והזווית הנמדדת.
// הנתונים מופרדים בפסיק לצורך העברתם
// לאקסל וניתוח תגובת המערכת.
void print_results(unsigned long current_time)
{
    Serial.print((current_time - start_time) / 1000.0, 3);
    Serial.print(",");
    Serial.println(angle_deg, 2);
}


// אתחול התקשורת והגדרת פיני המנוע כפלט.
// המנוע נשאר כבוי עד לקבלת קלט תקין מהמשתמש.
void setup()
{
    Serial.begin(9600);

    pinMode(enA, OUTPUT);
    pinMode(MOTOR_CW, OUTPUT);
    pinMode(MOTOR_CCW, OUTPUT);

    analogWrite(enA, 0);

    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);

    Serial.println("Enter Kp, Ki, Kd and desired angle");
}


// לולאת הבקרה הראשית האחראית על קבלת הקלט,
// מדידת הזווית, חישוב אות הבקרה והפעלת המנוע.
// בנוסף, הלולאה מתזמנת את הדפסת המדידות
// ובודקת שהמערכת אינה חורגת מתחום ההגנה.
void loop()
{
    if (Serial.available() > 0)
        get_user_input();

        // לפני הניסוי: הדפסת הזווית כדי לכוון את הזווית ההתחלתית ביד
    if (!active)
    {
        if (millis() - previous_print >= 200)
        {
            read_encoder();
            Serial.print("Angle: ");
            Serial.println(angle_deg, 1);
            previous_print = millis();
        }
        return;
    }

    unsigned long current_time = millis();

    // ביצוע בקרה כל 10 מילישניות לפחות,
    // תוך חישוב הזמן שעבר בפועל.
    if (current_time - previous_time >= 10)
    {
        float dt = (current_time - previous_time) / 1000.0;
        previous_time = current_time;

        read_encoder();

        // עצירת המנוע במקרה של חריגה מתחום ההגנה
        if (abs(angle_deg) > 60)
        {
            analogWrite(enA, 0);
            active = false;
            Serial.println("Angle out of range");
            return;
        }

        PID_control(dt);
        motor_control();

        // הדפסת מדידות כל 20 מילישניות לפחות,
        // לצורך בניית גרף זווית כפונקציה של הזמן.
        if (current_time - previous_print >= 20)
        {
            print_results(current_time);
            previous_print = current_time;
        }
    }
}
