const int JOY_X_PIN = 34;

void setup() {
  Serial.begin(115200);
  pinMode(JOY_X_PIN, INPUT);
}

void loop() {
  int xValue = analogRead(JOY_X_PIN);
  Serial.print("X: ");
  Serial.println(xValue);
  delay(100);
}
