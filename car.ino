/*
=====================================
NodeMCU-32S
ESP32 Core 3.x

TCRT5000
黑=0
白=1

S1 S2 S3 S4 S5
34 35 13 14 27

L298N
IN1=32
IN2=33
IN3=25
IN4=26

ENA=18
ENB=19
=====================================
*/

#define S1 34
#define S2 35
#define S3 13
#define S4 14
#define S5 27

#define IN1 32
#define IN2 33
#define IN3 25
#define IN4 26

#define ENA 18
#define ENB 19

//======================
// PID參數
//======================

float Kp = 60.0;
float Ki = 0.0;
float Kd = 25.0;

int baseSpeed = 210;

//======================

float error = 0;
float lastError = 0;
float integral = 0;

unsigned long lostStart = 0;
bool lostMode = false;

int lastDirection = 0;

//======================

void setup()
{
  Serial.begin(115200);

  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcAttach(ENA, 1000, 8);
  ledcAttach(ENB, 1000, 8);

  stopMotor();

  delay(1000);
}

//======================

void loop()
{
  float pos = getPosition();

  Serial.println(pos);

  // =====================
  // 失線
  // =====================

  if(pos == 999)
  {
    handleLost();
    return;
  }

  lostMode = false;

  // =====================
  // PID
  // =====================

  error = pos;

  integral += error;

  float derivative =
      error - lastError;

  float correction =
      Kp * error +
      Ki * integral +
      Kd * derivative;

  lastError = error;

  int leftSpeed =
      baseSpeed - correction;

  int rightSpeed =
      baseSpeed + correction;

  leftSpeed =
      constrain(leftSpeed,0,255);

  rightSpeed =
      constrain(rightSpeed,0,255);

  if(error < -0.2)
    lastDirection = -1;

  if(error > 0.2)
    lastDirection = 1;

  setMotor(leftSpeed,rightSpeed);

  delay(5);
}

//======================
// 計算位置
//======================

float getPosition()
{
  int s[5];

  // 黑線=1
  s[0] = !digitalRead(S1);
  s[1] = !digitalRead(S2);
  s[2] = !digitalRead(S3);
  s[3] = !digitalRead(S4);
  s[4] = !digitalRead(S5);

  int weight[5] =
  {
    -2,
    -1,
     0,
     1,
     2
  };

  float total = 0;
  float sum = 0;

  for(int i=0;i<5;i++)
  {
    total += s[i];
    sum += s[i] * weight[i];
  }

  if(total == 0)
    return 999;

  return sum / total;
}

//======================
// 失線處理
//======================

void handleLost()
{
  if(!lostMode)
  {
    lostMode = true;
    lostStart = millis();
  }

  // 6秒停機

  if(millis() - lostStart > 6000)
  {
    stopMotor();

    while(true)
    {
    }
  }

  // 最後看到左邊

  if(lastDirection < 0)
  {
    rotateLeft(120);
  }

  // 最後看到右邊

  else if(lastDirection > 0)
  {
    rotateRight(120);
  }

  else
  {
    rotateLeft(100);
  }
}

//======================
// 前進
//======================

void setMotor(int leftPWM,int rightPWM)
{
  digitalWrite(IN1,HIGH);
  digitalWrite(IN2,LOW);

  digitalWrite(IN3,HIGH);
  digitalWrite(IN4,LOW);

  ledcWrite(ENA,leftPWM);
  ledcWrite(ENB,rightPWM);
}

//======================
// 左搜尋
//======================

void rotateLeft(int pwm)
{
  digitalWrite(IN1,LOW);
  digitalWrite(IN2,HIGH);

  digitalWrite(IN3,HIGH);
  digitalWrite(IN4,LOW);

  ledcWrite(ENA,pwm);
  ledcWrite(ENB,pwm);
}

//======================
// 右搜尋
//======================

void rotateRight(int pwm)
{
  digitalWrite(IN1,HIGH);
  digitalWrite(IN2,LOW);

  digitalWrite(IN3,LOW);
  digitalWrite(IN4,HIGH);

  ledcWrite(ENA,pwm);
  ledcWrite(ENB,pwm);
}

//======================

void stopMotor()
{
  ledcWrite(ENA,0);
  ledcWrite(ENB,0);

  digitalWrite(IN1,LOW);
  digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);
  digitalWrite(IN4,LOW);
}