#include <SPI.h>
#include <MFRC522.h>
#include <Servo.h>

/*
  Industrial-Style RFID Entry and Exit Access Control System
  Board: Arduino UNO

  Shared SPI pins for both MFRC522 readers:
    MOSI -> D11
    MISO -> D12
    SCK  -> D13

  Each MFRC522 reader must have a separate SS/SDA pin.
*/

// -------------------- Pin Definitions --------------------

// Entry RFID reader
#define ENTRY_SS_PIN 10
#define ENTRY_RST_PIN 9

// Exit RFID reader
#define EXIT_SS_PIN 8
#define EXIT_RST_PIN 7

// Servo motors
#define ENTRY_SERVO_PIN 5
#define EXIT_SERVO_PIN 6

// -------------------- System Settings --------------------

#define GATE_CLOSED_ANGLE 0
#define GATE_OPEN_ANGLE 90

const unsigned long GATE_OPEN_TIME_MS = 3000;
const unsigned long DUPLICATE_TIMEOUT_MS = 1500;

// -------------------- RFID Objects --------------------

MFRC522 entryReader(ENTRY_SS_PIN, ENTRY_RST_PIN);
MFRC522 exitReader(EXIT_SS_PIN, EXIT_RST_PIN);

// -------------------- Servo Objects --------------------

Servo entryServo;
Servo exitServo;

// -------------------- Authorized RFID UIDs --------------------

// This project uses 4-byte UIDs. Add more authorized cards below.
const byte authorizedUIDs[][4] = {
  {0x07, 0x76, 0x35, 0x25},
  {0x12, 0x34, 0x56, 0x78}
};

const byte AUTHORIZED_CARD_COUNT = sizeof(authorizedUIDs) / sizeof(authorizedUIDs[0]);
const byte AUTHORIZED_UID_SIZE = 4;

// -------------------- Gate State --------------------

bool entryGateOpen = false;
bool exitGateOpen = false;

unsigned long entryGateOpenedAt = 0;
unsigned long exitGateOpenedAt = 0;

// -------------------- Anti-Duplicate State --------------------

byte lastEntryUID[10];
byte lastExitUID[10];
byte lastEntryUIDSize = 0;
byte lastExitUIDSize = 0;

unsigned long lastEntryScanAt = 0;
unsigned long lastExitScanAt = 0;

// -------------------- SPI Reader Selection --------------------

void deselectAllReaders()
{
  digitalWrite(ENTRY_SS_PIN, HIGH);
  digitalWrite(EXIT_SS_PIN, HIGH);
}

void selectReader(byte ssPin)
{
  deselectAllReaders();
  digitalWrite(ssPin, LOW);
}

// -------------------- Utility Functions --------------------

bool uidEquals(byte *a, byte aSize, byte *b, byte bSize)
{
  if (aSize != bSize)
  {
    return false;
  }

  for (byte i = 0; i < aSize; i++)
  {
    if (a[i] != b[i])
    {
      return false;
    }
  }

  return true;
}

void copyUID(byte *destination, byte *source, byte size)
{
  for (byte i = 0; i < size; i++)
  {
    destination[i] = source[i];
  }
}

void printUID(byte *uid, byte size)
{
  for (byte i = 0; i < size; i++)
  {
    if (uid[i] < 0x10)
    {
      Serial.print("0");
    }

    Serial.print(uid[i], HEX);

    if (i < size - 1)
    {
      Serial.print(" ");
    }
  }
}

bool isAuthorized(byte *uid, byte size)
{
  if (size != AUTHORIZED_UID_SIZE)
  {
    return false;
  }

  for (byte cardIndex = 0; cardIndex < AUTHORIZED_CARD_COUNT; cardIndex++)
  {
    bool match = true;

    for (byte byteIndex = 0; byteIndex < AUTHORIZED_UID_SIZE; byteIndex++)
    {
      if (uid[byteIndex] != authorizedUIDs[cardIndex][byteIndex])
      {
        match = false;
        break;
      }
    }

    if (match)
    {
      return true;
    }
  }

  return false;
}

bool isDuplicateScan(byte *currentUID, byte currentSize, byte *lastUID, byte lastSize, unsigned long lastScanAt)
{
  if (millis() - lastScanAt > DUPLICATE_TIMEOUT_MS)
  {
    return false;
  }

  return uidEquals(currentUID, currentSize, lastUID, lastSize);
}

// -------------------- Gate Control --------------------

void openEntryGate()
{
  if (!entryGateOpen)
  {
    entryServo.write(GATE_OPEN_ANGLE);
    entryGateOpen = true;
    entryGateOpenedAt = millis();
    Serial.println("ENTRY GATE OPEN");
  }
}

void closeEntryGate()
{
  if (entryGateOpen)
  {
    entryServo.write(GATE_CLOSED_ANGLE);
    entryGateOpen = false;
    Serial.println("ENTRY GATE CLOSED");
  }
}

void openExitGate()
{
  if (!exitGateOpen)
  {
    exitServo.write(GATE_OPEN_ANGLE);
    exitGateOpen = true;
    exitGateOpenedAt = millis();
    Serial.println("EXIT GATE OPEN");
  }
}

void closeExitGate()
{
  if (exitGateOpen)
  {
    exitServo.write(GATE_CLOSED_ANGLE);
    exitGateOpen = false;
    Serial.println("EXIT GATE CLOSED");
  }
}

void updateGateTimers()
{
  unsigned long now = millis();

  if (entryGateOpen && now - entryGateOpenedAt >= GATE_OPEN_TIME_MS)
  {
    closeEntryGate();
  }

  if (exitGateOpen && now - exitGateOpenedAt >= GATE_OPEN_TIME_MS)
  {
    closeExitGate();
  }
}

// -------------------- RFID Reader Handling --------------------

bool readCardFromReader(MFRC522 &reader, byte ssPin)
{
  selectReader(ssPin);

  if (!reader.PICC_IsNewCardPresent())
  {
    deselectAllReaders();
    return false;
  }

  if (!reader.PICC_ReadCardSerial())
  {
    deselectAllReaders();
    return false;
  }

  return true;
}

void finishReaderTransaction(MFRC522 &reader)
{
  reader.PICC_HaltA();
  reader.PCD_StopCrypto1();
  deselectAllReaders();
}

void checkEntryReader()
{
  if (!readCardFromReader(entryReader, ENTRY_SS_PIN))
  {
    return;
  }

  byte *uid = entryReader.uid.uidByte;
  byte uidSize = entryReader.uid.size;
  unsigned long now = millis();

  if (isDuplicateScan(uid, uidSize, lastEntryUID, lastEntryUIDSize, lastEntryScanAt))
  {
    finishReaderTransaction(entryReader);
    return;
  }

  copyUID(lastEntryUID, uid, uidSize);
  lastEntryUIDSize = uidSize;
  lastEntryScanAt = now;

  Serial.print("ENTRY UID: ");
  printUID(uid, uidSize);
  Serial.println();

  bool authorized = isAuthorized(uid, uidSize);
  finishReaderTransaction(entryReader);

  if (authorized)
  {
    Serial.println("ENTRY ACCESS GRANTED");
    openEntryGate();
  }
  else
  {
    Serial.println("ACCESS DENIED");
  }
}

void checkExitReader()
{
  if (!readCardFromReader(exitReader, EXIT_SS_PIN))
  {
    return;
  }

  byte *uid = exitReader.uid.uidByte;
  byte uidSize = exitReader.uid.size;
  unsigned long now = millis();

  if (isDuplicateScan(uid, uidSize, lastExitUID, lastExitUIDSize, lastExitScanAt))
  {
    finishReaderTransaction(exitReader);
    return;
  }

  copyUID(lastExitUID, uid, uidSize);
  lastExitUIDSize = uidSize;
  lastExitScanAt = now;

  Serial.print("EXIT UID: ");
  printUID(uid, uidSize);
  Serial.println();

  bool authorized = isAuthorized(uid, uidSize);
  finishReaderTransaction(exitReader);

  if (authorized)
  {
    Serial.println("EXIT ACCESS GRANTED");
    openExitGate();
  }
  else
  {
    Serial.println("ACCESS DENIED");
  }
}

// -------------------- Setup and Main Loop --------------------

void setup()
{
  Serial.begin(9600);

  pinMode(ENTRY_SS_PIN, OUTPUT);
  pinMode(EXIT_SS_PIN, OUTPUT);
  deselectAllReaders();

  SPI.begin();

  selectReader(ENTRY_SS_PIN);
  entryReader.PCD_Init();
  deselectAllReaders();

  selectReader(EXIT_SS_PIN);
  exitReader.PCD_Init();
  deselectAllReaders();

  entryServo.attach(ENTRY_SERVO_PIN);
  exitServo.attach(EXIT_SERVO_PIN);

  entryServo.write(GATE_CLOSED_ANGLE);
  exitServo.write(GATE_CLOSED_ANGLE);

  Serial.println("RFID ENTRY AND EXIT ACCESS CONTROL SYSTEM READY");
}

void loop()
{
  checkEntryReader();
  checkExitReader();
  updateGateTimers();
}
