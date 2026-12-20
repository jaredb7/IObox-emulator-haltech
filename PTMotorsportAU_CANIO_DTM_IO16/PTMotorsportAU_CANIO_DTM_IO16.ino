// Original works by https://github.com/tolunaygul
// Modified by Peter at PT Motorsport AU to suit the line of PT Motorsport products
// This code is for the v1.3 IO-MINI Board & v1.1 IO-DTM Board
// Revised for new Muxed CAN Protocol
// Originally Created DEC 2025

#include <mcp_can.h>
#include <SPI.h>
#include <EEPROM.h>
#include <avr/wdt.h>

// Firmware version for the PTM IO16 DTM Board
struct FirmwareVersion
{
	uint8_t bootVersion = 2;
	uint8_t major = 1;
	uint8_t minor = 58;
	uint8_t bugfix = 0;
	uint8_t release = 0; // 0 = "- Release", 10X = "- BetaX", 20X = "- AlphaX"
};

//	Create a global instance of FirmwareVersion to hold the firmware version information
const FirmwareVersion fwVersion;

// Define a structure to hold device information (serial number)
struct DeviceInfo
{
	uint32_t magic;
	uint8_t serialBytes[6]; // 12-digit serial packed as BCD (2 digits per byte)
	uint8_t boxMode;		// IOA or IOB mode as commanded by ECU using Swap ID button
};
// Define a magic number to identify valid EEPROM data
#define DEVICE_INFO_MAGIC 0x494F3136UL // "IO16" in ASCII
//  Calculate the EEPROM address for storing device information (magic number + serial number, etc)
const int DEVICE_INFO_ADDR = EEPROM.length() - sizeof(DeviceInfo);
// Create a global instance of DeviceInfo to hold the device information
DeviceInfo deviceInfo;

// CAN Data storage variables
constexpr uint8_t MAX_CAN_MESSAGES = 8; // Max number of CAN frames that can be processed per iteration
long unsigned int rxId; // storage for can data
unsigned char len = 0;	// storage for can data // FIX: Added initialization and semicolon
unsigned char rxBuf[8]; // storage for can data
unsigned int canTxRetries = 0;	// storage for debugging can send retries
unsigned int canTxFailures = 0; // storage for debugging can send failures
unsigned long CANMessageTimeout = 2000; // 2000ms timeout for CAN messages
unsigned long lastCANMessageTime = 0; // storage for last received CAN message time

#define CAN0_INT 2				// Set INT to pin 2
MCP_CAN CAN0(4);				// set CS pin to 4

#define LED_PIN A5 // Set CAN LED pin to analog pin 5
int analogValue = 0; // storage for analog read value of A7 to determine if IO Box A or B

// =========================================================================
// 1. NEW CAN PROTOCOL DEFINITIONS (Based on Base ID 0x6A8)
// =========================================================================
// --- Base ID's ---
const long unsigned int HALTECH_IO16_BASE_ID_A = 0x6A8;
const long unsigned int HALTECH_IO16_BASE_ID_B = 0x6B0;

// --- Incoming Messages (RX) ---
// HBO Control (0x6A8) Mux ID 2 (Half Bridge) - Duty Cycle/Frequency control (HBO1, HBO2 only)
const long unsigned int HBO_CONTROL_ID = 0x6A8;
// HBO Config (0x6A9) Mux ID 2 (HBO Config), 3 (SPI Config), and 4 (AVI Config)
const long unsigned int HBO_CONFIG_ID = 0x6A9; // 0x6A8 + 1
const long unsigned int CAN_ID_RESET_SWAP_REQ = 0x6CA; // ECU request to soft reset or swap between IO Box A and B (0x6CA)


// --- Outgoing Messages (TX) ---
const long unsigned int HBO_STATUS_ID = 0x6AC;	 // 0x6A8 + 4 - Mux ID 2 (Half Bridge) - HBO Status
const long unsigned int SPI_STATUS_ID = 0x6AB;	 // 0x6A8 + 3 - Mux ID 3 (SPI) - DPI/SPI status
const long unsigned int AVI_STATUS_ID_1 = 0x330; // AVI 1-4 State/Voltage
const long unsigned int AVI_STATUS_ID_2 = 0x331; // AVI 5-8 State/Voltage --UNUSED, kept here for documentation
const long unsigned int SPI_STATUS_ID_1 = 0x332; // SPI 1-4 State/Voltage
const long unsigned int SPI_STATUS_ID_2 = 0x333; // SPI 1-4 Frequency
const long unsigned int CAN_ID_RESET_SWAP_ACK = 0x6CB; // IO16 acknowledgment of swap request (0x6CB) - Sent to ECU


// The base CAN addresses are used here. They are adjusted in setup() based on A7 input.
long unsigned int HBOControlCANAddress = HBO_CONTROL_ID; // Used for HBO Control 	(0x6A8)
long unsigned int HBOConfigCANAddress = HBO_CONFIG_ID;	 // Used for HBO Config 		(0x6A9)
long unsigned int HBOCStatusCANAddress = HBO_STATUS_ID;	 // Used for HBO Status 		(0x6AC)
long unsigned int AVIsendCANAddress = AVI_STATUS_ID_1;	 // Used for AVI Status	 	(0x330)
long unsigned int DPIsendCANAddress = SPI_STATUS_ID;	 // Used for SPI/DPI Status 	(0x6AB)
long unsigned int SPIsendCANAddress1 = SPI_STATUS_ID_1;	 // Used for SPI 1 Status 	(0x332)
long unsigned int SPIsendCANAddress2 = SPI_STATUS_ID_2;	 // Used for SPI 2 Status	(0x333)
//
long unsigned int BoxInfoCANAddress = HALTECH_IO16_BASE_ID_A + 5U; // Used for Reporting IOBox Info (0x6A8 + 5 = 0x6AD)
long unsigned int BoxDiagCANAddress = HALTECH_IO16_BASE_ID_A + 6U ; // Used for Reporting IOBox Daig info (0x6A8 + 6 = 0x6AE)
long unsigned int CANIDSwapResetAddress = CAN_ID_RESET_SWAP_REQ;	 // Used for swap request and reset request message (0x6CA)
long unsigned int CANIDSwapResetAckAddress = CAN_ID_RESET_SWAP_ACK; // Used for swap & reset acknowledgment message (0x6CB)

// Mux ID definitions
const int MUX_ID_HBO = 2;
const int MUX_ID_SPI = 3;
const int MUX_ID_AVI = 4;
const int MUX_ID_DPI = 5;
const int MUX_ID_DPO = 6;

// Other constants
static const uint8_t swapAck[8] = {0x01, 0x6E, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};	 // Swap ID acknowledgment message data
static const uint8_t resetAck[8] = {0x03, 0x51, 0x03, 0x00, 0xAA, 0xAA, 0xAA, 0xAA}; // Reset acknowledgment message data
static const uint16_t batVoltageMv = 12345;											 // 12345 mV = 12.345 V

// =========================================================================
// 2. HBO CONTROL VARIABLES (DPO names retained, now Half Bridge)
// =========================================================================

// HBO Output (Duty Cycle 0-1000, Frequency 0-1000)
unsigned int DPO1duty = 0; // Now HBO1 duty cycle
unsigned int DPO2duty = 0; // Now HBO2 duty cycle
unsigned int DPO3duty = 0; // Now HBO3 duty cycle
unsigned int DPO4duty = 0; // Now HBO4 duty cycle

unsigned int DPO1freq = 0; // Now HBO1 frequency
unsigned int DPO2freq = 0; // Now HBO2 frequency
unsigned int DPO3freq = 0; // Now HBO3 frequency
unsigned int DPO4freq = 0; // Now HBO4 frequency

// =========================================================================
// 3. IO STATES AND MAPPINGS (Adjusted for new protocol)
// =========================================================================

// Define Digital Output Active and Safe States
// Define the digital pins for the HBO outputs
const int DPO1 = 5;	 // HBO1
const int DPO2 = 6;	 // HBO2
const int DPO3 = 9;	 // HBO3
const int DPO4 = 10; // HBO4

// Safe state of the HBOs (read from EEPROM/CAN 0x6A9)
bool safeStateDPO1, safeStateDPO2, safeStateDPO3, safeStateDPO4;
// Active state of the HBOs (read from CAN 0x6A9)
bool activeStateDPO1, activeStateDPO2, activeStateDPO3, activeStateDPO4;
// Store the last time a DPO control message was received for each HBO (0-3)
long DPOlastMessageTime[4] = {0, 0, 0, 0};

// define the digital pins for the DPI inputs
const int DPI1input = 3;  // dpi 1 input (Interrupt Pin)
const int DPI2input = 7;  // dpi 2 input
const int DPI3input = 8;  // dpi 3 input
const int DPI4input = A4; // dpi 4 input

bool DPI1in = 0; // storage for digital input value as bool
bool DPI2in = 0; // storage for digital input value as bool
bool DPI3in = 0; // storage for digital input value as bool
bool DPI4in = 0; // storage for digital input value as bool

// SPI(DPI) Configuration (NOT currently stored/read from EEPROM)
// Bit 7-6: Pin Mode (0=Reluctor, 1=Hall Effect, 2=Custom). Default Hall Effect (1) --Incorrect?
// byte SPI_MODE_DPI1 = 1;
// SPI Config storage
struct SPIConfigStruct
{
	byte pinMode;
	bool edgeSelect;
	bool pullUp;
	bool lastState;
};
// Default values
SPIConfigStruct SpiConfigs[4] = {
	{1, 0, 0, 0},
	{1, 0, 0, 0},
	{1, 0, 0, 0},
	{1, 0, 0, 0}};

// AVI Threshold Storage
struct AVIConfigStruct
{
	unsigned int ON_TH;
	unsigned int OFF_TH;
};
// Default values to something impossible so we know if they get set
AVIConfigStruct AviConfigs[4] = {
	{65535, 65535},
	{65535, 65535},
	{65535, 65535},
	{65535, 65535}};

// DPI 1 Freq Calculation storage
volatile unsigned long lastTime = 0; // DI1 time storage (Freq read)
volatile unsigned long highTime = 0;
volatile unsigned long lowTime = 0;
volatile bool lastState = LOW;
volatile unsigned long lastInterruptTime = 0;
const unsigned long timeoutInterval = 2000000; // 2 seconds in microseconds

// =========================================================================
// 4. TASK INTERVALS
// =========================================================================
// Task Intervals (in milliseconds)
unsigned long canLEDBlinkInterval = 200;	// 200ms (5hz) interval for Blinking the LED
unsigned long canLEDBlinkMillis = 0;		// storage for millis counter

// Protype functions to keep Arduino IDE happy
void SendAnalogAndSPIStatus();
void CheckDPOSafeSateTimeout();
void SendDPIValues_NewProtocol();
void SendHalfBridgeStatus();
void SendBoxStatus();
// void SendBoxDiag();
void debugPrint();

// Task structure to hold interval, last run time, and handler function pointer
struct Task
{
	uint32_t interval;
	uint32_t lastRun;
	void (*handler)();
};

// Define the tasks with their intervals and handler functions
Task tasks[] =
	{
	  // {2000, 0, debugPrint}, // 2000ms interval for serial print debug, left commented out at the top for clarity & ease of enabling
		{10, 0, SendAnalogAndSPIStatus},	// 10ms (100hz) interval for AVI Status
		{20, 0, CheckDPOSafeSateTimeout},	// 20ms (50hz) interval for DPO safe state check
		{50, 0, SendDPIValues_NewProtocol}, // 50ms (20hz) interval for SPI Status 0x6AB
		{200, 0, SendHalfBridgeStatus}, // 200ms (5hz) interval for HBO Status
		{500, 0, SendBoxStatus}, // 500ms (2hz) interval for Sending Box Status Frame
		// {500, 0, SendBoxDiag} // 500ms (2hz) interval for Sending Box Diagnostic Frame containing serial number, rail temps and voltages
};

// =========================================================================
// 5. HELPER FUNCTIONS
// =========================================================================

/**
 * @brief Extracts a 16-bit value from the buffer (MSB at index, LSB at index+1)
 * @param buf The CAN receive buffer (rxBuf)
 * @param msbIndex The index of the Most Significant Byte (MSB)
 * @return The 16-bit unsigned integer value.
 */
unsigned int getUint16_MSBLSB(unsigned char buf[], int msbIndex)
{
	// Note: This assumes Byte X is MSB and Byte X+1 is LSB.
	// For DPO duty cycle: Byte 1 is MSB, Byte 2 is LSB. msbIndex should be 1.
	// For DPO frequency: Byte 3 is MSB, Byte 4 is LSB. msbIndex should be 3.
	return ((unsigned int)buf[msbIndex] << 8) | (unsigned int)buf[msbIndex + 1];
}

/**
 * @brief Extracts a 16-bit value from the buffer (LSB at index, MSB at index+1)
 * Used for existing AVI/analog value structure
 * @param buf The CAN receive buffer (rxBuf)
 * @param lsbIndex The index of the Least Significant Byte (LSB)
 * @return The 16-bit unsigned integer value.
 */
unsigned int getUint16_LSBMSB(unsigned char buf[], int lsbIndex)
{
	return (unsigned int)buf[lsbIndex] | ((unsigned int)buf[lsbIndex + 1] << 8);
}

/**
 * @brief Sends a CAN message with retries and added delays as needed.
 * @param id The CAN ID to send the message to.
 * @param len The length of the data (0-8).
 * @param data Pointer to the data buffer to send.
 * @return true if the message was sent successfully, false if it failed after 3 attempts.
 */
bool SendCANMessage(uint16_t id, uint8_t len, uint8_t *data)
{
	const uint8_t MAX_RETRIES = 3;

	for (uint8_t attempt = 0; attempt < MAX_RETRIES; attempt++)
	{
		if (CAN0.sendMsgBuf(id, 0, len, data) == CAN_OK)
		{
			return true;
		}

		canTxRetries++;
		delayMicroseconds(220);
	}

	canTxFailures++;
	return false;
}

/**
 * @brief Generates a human-readable firmware version string.
 * @param buffer Destination character array for the formatted version string.
 * @param bufferSize Total size of the destination buffer, including null terminator.
 */
void getFirmwareVersion(char *buffer, size_t bufferSize)
{
	const char *releaseType = "";

	if (fwVersion.release >= 200)
		releaseType = "Alpha";
	else if (fwVersion.release >= 100)
		releaseType = "Beta";
	else
		releaseType = "Release";

	snprintf(buffer, bufferSize,
			 "V%u.%u.%u - %s (Boot Version: %u)",
			 fwVersion.major,
			 fwVersion.minor,
			 fwVersion.bugfix,
			 releaseType,
			 fwVersion.bootVersion);
}

/**
 * @brief Performs a hardware reset using the watchdog timer.
 */
void hardwareReset()
{
	wdt_disable();
	wdt_enable(WDTO_15MS); // Set watchdog timer to 15 milliseconds
	while (1)
	{
		// Wait in an infinite loop until the chip resets
	} 
}

/**
 * @brief Parses and validates swap request CAN message then extracts the requested box ID.
 * @param data Pointer to the CAN message data.
 * @param dlc The data length code (should be 8).
 * @param requestedBoxId Reference to store the extracted requested box ID.
 */
bool parseSwapRequest(const uint8_t *data, uint8_t dlc, uint8_t &requestedBoxId)
{
	if (dlc != 8)
	{
		return false;
	}

	if (data[0] != 0x04 ||
		data[1] != 0x2E ||
		data[2] != 0x43 ||
		data[3] != 0x2B ||
		data[5] != 0x55 ||
		data[6] != 0x55 ||
		data[7] != 0x55)
	{
		return false;
	}
	// Specification says valid IDs are 0-3
	// However, only 0 and 1 are valid for this board, making the assumption that 0=> Box A and 1=> Box B
	// PD16's or other boards would likely use the whole range of 0-3 as 0=> PD16 A, 1=> PD16 B, 2=> PD16 C, 3=> PD16 D
	if (data[4] > 1)
	{
		return false;
	}

	requestedBoxId = data[4];

	return true;
}

/**
 * @brief Parses and validates reset request CAN message, then returns true
 */
bool parseResetRequest(const uint8_t *data, uint8_t dlc)
{
	if (dlc != 8)
	{
		return false;
	}

	// Validate the reset request message structure based on the expected byte values
	if (data[0] != 0x02 ||
		data[1] != 0x11 ||
		data[3] != 0x55 ||
		data[4] != 0x55 ||
		data[5] != 0x55 ||
		data[6] != 0x55 ||
		data[7] != 0x55)
	{
		return false;
	}

	// Continue request message structure verification
	// 0x03 (soft reset), (could be 0x01 for hard reset or 0x02 for key on/off reset)
	if ((data[2] < 0x01) || (data[2] > 0x03))
	{
		return false;
	}

	return true;
}

/**
 * @brief Saves the device information (serial number, magic number) to EEPROM.
 */
void saveDeviceInfo()
{
	EEPROM.put(
		DEVICE_INFO_ADDR,
		deviceInfo);
}

/**
 * @brief Loads the device information (serial number, magic number) from EEPROM.
 */
void loadDeviceInfo()
{
	EEPROM.get(
		DEVICE_INFO_ADDR,
		deviceInfo);
}

/**
 * @brief Generates a random serial number with a fixed prefix "5016" and random hex digits for the remaining.
 */
void generateSerialNumber()
{
	// Fixed "5016" prefix packed as two hexadecimal digits per byte.
	// Reprsenting ASCI "P16"
	deviceInfo.serialBytes[0] = 0x50; // P
	deviceInfo.serialBytes[1] = 0x16; // device family (IO 16)

	// Make RNG extra random with floating pin noise
	randomSeed(analogRead(A6));

	// Generate the remaining eight hexadecimal digits.
	deviceInfo.serialBytes[2] = static_cast<uint8_t>(random(0, 256));
	deviceInfo.serialBytes[3] = static_cast<uint8_t>(random(0, 256));
	deviceInfo.serialBytes[4] = static_cast<uint8_t>(random(0, 256));
	deviceInfo.serialBytes[5] = static_cast<uint8_t>(random(0, 256));
}

/**
 * @brief Initializes the device information. If the magic number is invalid, it generates a new serial number and sets default values.
 */
void initialiseDeviceInfo()
{
	loadDeviceInfo();

	if (deviceInfo.magic != DEVICE_INFO_MAGIC)
	{
		memset(&deviceInfo, 0, sizeof(deviceInfo));
		deviceInfo.magic = DEVICE_INFO_MAGIC;
		deviceInfo.boxMode = 0; // Default to Box A mode

		generateSerialNumber();
		saveDeviceInfo();
	}
}

/**
 * @brief Arduino setup function. Initializes serial communication, CAN bus, pin modes, and reads safe states from EEPROM.
 */
void setup()
{
	// Disable the watchdog timer immediately to prevent unexpected resets during initialization
	wdt_disable(); 

	// start serial port an send a message with delay for starting
	Serial.begin(115200);
	Serial.println(F("PTM IO DTM Board Initializing (New Protocol)..."));
	char versionString[40];
	getFirmwareVersion(versionString, sizeof(versionString));
	Serial.print(F("Firmware: "));
	Serial.println(versionString);

	delay(200);
	initialiseDeviceInfo();

	// IO Box A or B Mode (A7 is analog only, hence the analog read)
	pinMode(A7, INPUT);				  // Set the analog pin 7 as input (needs an external pullup resisitor 10k or 20k)
	analogValue = analogRead(A7); // Read the analog value from pin A7

	// Adjust the CAN addresses based on the hardware BOX B switch:
	// This is done early in to ensure the correct CAN IDs are used for the RX filters
	if (analogValue < 512 || deviceInfo.boxMode == 1)
	{	// Shift to IO Box B (0x6B0 base)
		// If the boxMode is not already set to 1, update it and save to EEPROM
		if(deviceInfo.boxMode != 1) {
			deviceInfo.boxMode = 1; // Set box mode to B
			saveDeviceInfo(); // Save the updated box mode to EEPROM
		}	

		HBOControlCANAddress = HALTECH_IO16_BASE_ID_B;		// Used for HBO Control (0x6B0)
		HBOConfigCANAddress = HALTECH_IO16_BASE_ID_B + 1U;	// Used for HBO Config 	(0x6B0 + 1 = 0x6B1)
		HBOCStatusCANAddress = HALTECH_IO16_BASE_ID_B + 4U; // Used for HBO Status 	(0x6B0 + 4 = 0x6B4)

		DPIsendCANAddress = HALTECH_IO16_BASE_ID_B + 3U; // IO16B SPI/DPI Status 	(0x6B0 + 3 = 0x6B3)
		AVIsendCANAddress = AVI_STATUS_ID_1 + 4U;		 // IO16B AVI Status 1 		(0x330 + 4 = 0x334)
		SPIsendCANAddress1 = SPI_STATUS_ID_1 + 4U;		 // IO16B SPI 1 Status(mv) 	(0x332 + 4 = 0x336)
		SPIsendCANAddress2 = SPI_STATUS_ID_2 + 4U;		 // IO16B SPI 2 Status(freq) (0x333 + 4 = 0x337)

		BoxInfoCANAddress = HALTECH_IO16_BASE_ID_B + 5U; 	// IOBox Info Reporting (0x6AD)
		BoxDiagCANAddress = HALTECH_IO16_BASE_ID_B + 6U; 	// IOBox Diag info Reporting (0x6AE)

		CANIDSwapResetAddress = CAN_ID_RESET_SWAP_REQ + 2U;	 	// IO16B swap request message (0x6CA + 2 = 0x6CC)
		CANIDSwapResetAckAddress = CAN_ID_RESET_SWAP_ACK + 2U; 	// IO16B swap acknowledgment message (0x6CB + 2 = 0x6CD)
	}else{
		// IO Box A Mode
		// If the boxMode is not already set to 0, update it and save to EEPROM
		if(deviceInfo.boxMode != 0) {
			deviceInfo.boxMode = 0; // Set box mode to B
			saveDeviceInfo(); // Save the updated box mode to EEPROM
		}	
	}

	// initialize canbus with 1000kbit and 8mhz xtal
	if (CAN0.begin(MCP_ANY, CAN_1000KBPS, MCP_8MHZ) == CAN_OK)
		Serial.println(F("MCP2515 Initialized Successfully!"));
	else
		Serial.println(F("Error Initializing MCP2515..."));

	// Accept only HBOControlCANAddress and HBOControlCANAddress + 1
	// Mask 0x7FE ignores CAN ID bit 0, allowing both consecutive IDs
	// to match filter value 0x6A8/0x6B0 while rejecting all other IDs.
	// RXB0 : Accept 0x6A8 and 0x6A9
	CAN0.init_Mask(0, 0, 0x7FE);		  // RXB0 mask
	CAN0.init_Filt(0, 0, HBOControlCANAddress); // RXF0
	CAN0.init_Filt(1, 0, HBOControlCANAddress); // RXF1

	// RXB1 : Accept only specified CAN IDs
	CAN0.init_Mask(1, 0, 0x7FF);		  // RXB1 mask
	CAN0.init_Filt(2, 0, CANIDSwapResetAddress); // RXF2
	// Unused filters - set to impossible IDs
	CAN0.init_Filt(3, 0, 0x7FF); // RXF3
	CAN0.init_Filt(4, 0, 0x7FF); // RXF4
	CAN0.init_Filt(5, 0, 0x7FF); // RXF5

	// Set operation mode to normal so the MCP2515 sends acks to received data.
	CAN0.setMode(MCP_NORMAL);

	pinMode(CAN0_INT, INPUT);	  // set INT pin to be an input
	digitalWrite(CAN0_INT, HIGH); // set INT pin high to enable interna pullup

	// Set the pin mode for HBOs
	pinMode(DPO1, OUTPUT);
	pinMode(DPO2, OUTPUT);
	pinMode(DPO3, OUTPUT);
	pinMode(DPO4, OUTPUT);

	// Read HBO safe state from EEPROM
	safeStateDPO1 = EEPROM.read(0);
	safeStateDPO2 = EEPROM.read(1);
	safeStateDPO3 = EEPROM.read(2);
	safeStateDPO4 = EEPROM.read(3);

	// Apply safe states immediately
	digitalWrite(DPO1, safeStateDPO1);
	digitalWrite(DPO2, safeStateDPO2);
	digitalWrite(DPO3, safeStateDPO3);
	digitalWrite(DPO4, safeStateDPO4);

	// Set the pin mode for DPIs
	pinMode(DPI1input, INPUT_PULLUP);
	pinMode(DPI2input, INPUT_PULLUP);
	pinMode(DPI3input, INPUT_PULLUP);
	pinMode(DPI4input, INPUT_PULLUP);

	// Set up the interrupt for DPI1 (pin D3) for frequency/duty cycle measurement
	attachInterrupt(digitalPinToInterrupt(DPI1input), handleDPI1Interrupt, CHANGE);

	pinMode(LED_PIN, OUTPUT);
	Serial.println(F("All OK")); // all ready to go !
}

void loop()
{
	ProcessCanMessages(); // Process incoming CAN messages in a loop until the interrupt pin goes high (no more messages).
	RunTasks(); // Run scheduled tasks based on their intervals and last run time.
}

/**
 * @brief Process incoming CAN messages in a loop until the interrupt pin goes high (no more messages).
 */
void ProcessCanMessages()
{
  // read can buffer when interrupted and jump to canRead for processing.
  for (uint8_t i = 0; i < MAX_CAN_MESSAGES; i++)
  {
    // Stop processing once CAN0_INT goes high - no more messages
    if (digitalRead(CAN0_INT) == HIGH)
      break;

    // Validate we read the buffer ok to avoid continuting if there are issues with buffer reads
    if (CAN0.readMsgBuf(&rxId, &len, rxBuf) != CAN_OK) // Read data: len = data length, buf = data byte(s)
      break;

    canRead();
  }
}


/**
 * @brief Run scheduled tasks based on their intervals and last run time.
 * Tasks are defined in tasks object array
 */
void RunTasks()
{
	uint32_t now = millis();

	for (uint8_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++)
	{
		if ((uint32_t)(now - tasks[i].lastRun) >= tasks[i].interval)
		{
			tasks[i].lastRun += tasks[i].interval;
			tasks[i].handler();
		}
	}
}

/**
 * @brief  Interrupt service routine for DPI1 (frequency/duty cycle measurement)
 */
void handleDPI1Interrupt()
{
	unsigned long currentTime = micros();
	bool currentState = digitalRead(DPI1input);

	if (currentState == HIGH && lastState == LOW)
	{
		// Rising edge
		lowTime = currentTime - lastTime;
		lastTime = currentTime;
	}
	else if (currentState == LOW && lastState == HIGH)
	{
		// Falling edge
		highTime = currentTime - lastTime;
		lastTime = currentTime;
	}

	lastState = currentState;
	lastInterruptTime = currentTime; // Update the last interrupt time
}

/**
 * @brief Processes incoming CAN messages based on their ID and Mux Index.
 * Handles HBO Control (0x6A8), HBO Config (0x6A9), and SPI/AVI Config (0x6A9).
 */
void canRead()
{
	lastCANMessageTime = millis();

	// Byte 0 contains Mux ID (bits 7-5) and Mux Index (bits 3-0)
	int mux_id = (rxBuf[0] >> 5) & 0x07; // bits 7-5
	int mux_index = rxBuf[0] & 0x0F;	 // bits 3-0

	if (rxId == HBOControlCANAddress)
	{ // 0x6A8(A)/0x6B0(B): HBO Duty Cycle and Frequency
		if (mux_id == MUX_ID_HBO && len >= 5)
		{ // Must be Mux ID 2 for Half Bridge

			// NEW MAPPING: Duty Cycle is 1:7 - 2:0 (16-bit)
			// Frequency is 3:7 - 4:0 (16-bit)
			unsigned int duty_cycle = getUint16_MSBLSB(rxBuf, 1); // MSB at Byte 1, LSB at Byte 2
			unsigned int frequency = getUint16_MSBLSB(rxBuf, 3);  // MSB at Byte 3, LSB at Byte 4

			switch (mux_index)
			{
			case 0: // HBO1
				DPO1duty = duty_cycle;
				DPO1freq = frequency;
				DPOlastMessageTime[0] = millis(); // Update last message time for HBO1
				break;
			case 1: // HBO2
				DPO2duty = duty_cycle;
				DPO2freq = frequency;
				DPOlastMessageTime[1] = millis(); // Update last message time for HBO2
				break;
			case 2: //HBO3
				DPO3duty = duty_cycle;
				DPO3freq = frequency;
				DPOlastMessageTime[2] = millis(); // Update last message time for HBO3
				break;
			case 3: //HBO4
				DPO4duty = duty_cycle;
				DPO4freq = frequency;
				DPOlastMessageTime[3] = millis(); // Update last message time for HBO4
				break;
			default:
				// Ignore control for HBO5+ if it arrives on 0x6A8
				break;
			}
			DriveDigitalPin();
		}
	}
	else if (rxId == HBOConfigCANAddress)
	{ // 0x6A9(A)/0x6B1(B): HBO, SPI, AVI Configuration
		if (mux_id == MUX_ID_HBO && len >= 2)
		{ // Mux ID 2: HBO Configuration

			// Byte 1: Bits 2-1: Safe State, Bit 0: Active State
			byte safe_state_raw = (rxBuf[1] >> 1) & 0x03; // Bits 2-1
			bool active_state_raw = bitRead(rxBuf[1], 0); // Bit 0 (0=low, 1=high)

			// Safe State: 0=inactive (LOW), 1=active (HIGH), 2=open circuit (Treat 1 and 2 as HIGH safe state)
			bool newSafeState = (safe_state_raw == 1 || safe_state_raw == 2);

			switch (mux_index)
			{
			case 0: // HBO1
				if (newSafeState != safeStateDPO1)
				{
					safeStateDPO1 = newSafeState;
					EEPROM.write(0, safeStateDPO1);
				}
				activeStateDPO1 = active_state_raw;
				break;
			case 1: // HBO2
				if (newSafeState != safeStateDPO2)
				{
					safeStateDPO2 = newSafeState;
					EEPROM.write(1, safeStateDPO2);
				}
				activeStateDPO2 = active_state_raw;
				break;
			case 2: // HBO3
				if (newSafeState != safeStateDPO3)
				{
					safeStateDPO3 = newSafeState;
					EEPROM.write(2, safeStateDPO3);
				}
				activeStateDPO3 = active_state_raw;
				break;
			case 3: // HBO4
				if (newSafeState != safeStateDPO4)
				{
					safeStateDPO4 = newSafeState;
					EEPROM.write(3, safeStateDPO4);
				}
				activeStateDPO4 = active_state_raw;
				break;
			default:
				// Ignore control for HBO5+ if it arrives on 0x6A9
				break;
			}

			// We ignore Retries, Drive Type, Retry Delay, Control Method, and Fuse Current for this board,
			// but the state and safety flags are updated.

			// Re-drive pin if safety state changed while CAN is active
			DriveDigitalPin();
		}
		else if (mux_id == MUX_ID_SPI && len >= 2)
		{ // Mux ID 3: SPI Configuration
			// Logic to store SPI configuration (Pin Mode, Edge Select, Thresholds, etc.) goes here.
			if (mux_index < 4)
			{
				// Incorrect??
				// Read Pin Mode (Bits 7-6 of Byte 1)
				SpiConfigs[mux_index].pinMode = (rxBuf[1] >> 6) & 0x03;

				// Read the Edge Select (Rising/Falling) and Pullup Mode
				// Raw bits show as
				// Rising & PU Disabled: [0], Rising & PU Enabled [10]
				// Falling & PU Disabled: [1], Falling & PU Enabled [11]
				SpiConfigs[mux_index].edgeSelect = (rxBuf[1] & (1 << 0)) != 0;
				SpiConfigs[mux_index].pullUp = (rxBuf[1] & (1 << 1)) != 0;
			}
		}
		else if (mux_id == MUX_ID_AVI && len >= 6)
		{ // Mux ID 4: AVI Configuration
			if (mux_index < 4)
			{
				// Logic to store AVI configuration (Switch On/Off Thresholds) goes here.
				// Thresholds are 16-bit (mV, 5000 = 5.00V)
				// Note: The hardware may scale 10V to 5V, but the protocol expects 5V thresholds.
				AviConfigs[mux_index].ON_TH = getUint16_MSBLSB(rxBuf, 2);  // 2:7 - 3:0
				AviConfigs[mux_index].OFF_TH = getUint16_MSBLSB(rxBuf, 4); // 4:7 - 5:0
			}
		}
	}
	else if (rxId == CANIDSwapResetAddress)
	{ // 0x6CA(A)/0x6CC(B): ECU request to swap between IO Box A and B
		uint8_t newId;

		if (parseSwapRequest(rxBuf, len, newId) && analogValue > 512)
		{
			// Only process if the analog value is above 512 (indicating Box A mode) and the Box B switch is not physically soldered for Box B. This prevents accidental swaps/flapping when the hardware switch is set to Box B.

			// Valid swap request - store NEW id
			// Only update if the new ID is different from the current box mode
			if (newId != deviceInfo.boxMode && newId <= 1)
			{
				deviceInfo.boxMode = newId;
				saveDeviceInfo();

				// Send acknowledgment back to ECU
				SendCANMessage(CANIDSwapResetAckAddress, 8, swapAck);
			}
		}

		if (parseResetRequest(rxBuf, len))
		{
			// Valid reset request received and processed
			SendCANMessage(CANIDSwapResetAckAddress, 8, resetAck); // Send acknowledgment message before resetting
			delay(140);											   // Small delay to ensure ACK message is sent before restarting
			hardwareReset();									   // Call the reset function to perform a watchdog hardware reset
		}
	}
	else
	{
		// Ignore other CAN IDs
	}
}

/**
 * @brief Checks if the CAN message timeout has occurred.
 * If no CAN message is received within 2 seconds, all HBOs revert to their saved safe state.
 */
void CheckDPOSafeSateTimeout()
{
	if (millis() - lastCANMessageTime > CANMessageTimeout)
	{
		// CAN Bus Timeout: Revert all DPOs to Safe State
		digitalWrite(DPO1, safeStateDPO1);
		digitalWrite(DPO2, safeStateDPO2);
		digitalWrite(DPO3, safeStateDPO3);
		digitalWrite(DPO4, safeStateDPO4);
		digitalWrite(LED_PIN, LOW); // Extinguish LED state

		return;
	}

	DriveDigitalPin(); // Ensures PWM is continuously running

	// CAN Bus is Active: Blink LED and ensure pins are being driven by the last received command
	unsigned long currentMillis = millis();

	if (currentMillis - canLEDBlinkMillis >= canLEDBlinkInterval)
	{
		canLEDBlinkMillis = currentMillis;
		digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // Blink the LED
	}
}

/**
 * @brief Drives a digital output pin with a specified duty cycle.
 * @param pin The pin to drive.
 * @param duty The duty cycle (0-1000).
 * @param activeState Active State - true if the pin is active high, false otherwise.
 */
inline void driveOutput(uint8_t pin, uint16_t duty, bool activeState)
{
	duty = min(duty, (uint16_t)1000);

	if (duty == 0)
	{
		// Duty is 0: Interpret as OFF
		digitalWrite(pin, activeState ? LOW : HIGH); // LOW if active HIGH, HIGH if active LOW
		return;
	}

	if (duty == 1000)
	{
		digitalWrite(pin, activeState ? HIGH : LOW);
		return;
	}

	// Duty is 1 to 1000: Interpret as PWM.
	// Map 0-1000 to 0-255.
	uint8_t pwm = (((uint32_t)duty * 255UL) + 500UL) / 1000U;

	// If LOW active, inversion is necessary so 100% commanded duty (255) results in 0 analogWrite
	// (which is 100% HIGH output for an active LOW device).
	if (!activeState)
	{
		pwm = 255 - pwm;
	}

	analogWrite(pin, pwm);
}

/**
 * @brief Applies the stored HBO duty cycle (DPOx_duty) to the physical pin,
 * respecting the configured active state (activeStateDPOx).
 */
void DriveDigitalPin()
{
	uint32_t now = millis();

	// The protocol uses Duty Cycle 0-1000 (0.0% to 100.0%)
	// analogWrite uses 0-255

	// ================= HBO 1 Logic =================
	if ((DPOlastMessageTime[0] == 0) || ((uint32_t)(now - DPOlastMessageTime[0]) > CANMessageTimeout))
	{
		// No recent command for HBO1: Revert to safe state
		digitalWrite(DPO1, safeStateDPO1);
	}
	else
	{
		driveOutput(DPO1, DPO1duty, activeStateDPO1);
	}

	// ================= HBO 2 Logic =================
	if ((DPOlastMessageTime[1] == 0) || ((uint32_t)(now - DPOlastMessageTime[1]) > CANMessageTimeout))
	{
		// No recent command for HBO2: Revert to safe state
		digitalWrite(DPO2, safeStateDPO2);
	}
	else
	{
		driveOutput(DPO2, DPO2duty, activeStateDPO2);
	}

	// ================= HBO 3 Logic =================
	if ((DPOlastMessageTime[2] == 0) || ((uint32_t)(now - DPOlastMessageTime[2]) > CANMessageTimeout))
	{
		// No recent command for HBO3: Revert to safe state
		digitalWrite(DPO3, safeStateDPO3);
	}
	else
	{
		driveOutput(DPO3, DPO3duty, activeStateDPO3);
	}

	// ================= HBO 4 Logic =================
	if ((DPOlastMessageTime[3] == 0) || ((uint32_t)(now - DPOlastMessageTime[3]) > CANMessageTimeout))
	{
		// No recent command for HBO4: Revert to safe state
		digitalWrite(DPO4, safeStateDPO4);
	}
	else
	{
		driveOutput(DPO4, DPO4duty, activeStateDPO4);
	}
}

/**
 * @brief Sends DPI/SPI status data via the new 0x6AB message.
 */
void SendDPIValues_NewProtocol()
{
	byte DPIdata[8] = {0};

	// 1. Calculate the duty cycle and frequency for DPI1
	noInterrupts();
	unsigned long currentTime = micros();
	unsigned long period = highTime + lowTime;
	// Calculate frequency in Hz (F = 1 / T in seconds)
	// Frequency = 1,000,000 / Period in microseconds (if Period > 0)
	unsigned int frequency = (period > 0) ? (1000000UL / period) : 0;
	// Duty Cycle (0-100%)
	unsigned long dutyCycle = (period > 0) ? (highTime * 100 / period) : 0;
	interrupts();

	// If timeout, set to 0
	if (currentTime - lastInterruptTime > timeoutInterval)
	{
		frequency = 0;
		dutyCycle = 0;
	}

	// 2. Read DPI states (DPI2, DPI3, DPI4 only provide state)
	DPI2in = !digitalRead(DPI2input);
	DPI3in = !digitalRead(DPI3input);
	DPI4in = !digitalRead(DPI4input);

	// 3. Pack Message 0x6AB (Mux ID 3 = SPI)
	// For a simpler implementation (all 4 SPI status in 4 sequential messages):
	for (int mux_index = 0; mux_index < 4; mux_index++)
	{
		// Reset buffer
		for (int i = 0; i < 8; i++)
			DPIdata[i] = 0;

		bool state = false;
		unsigned int voltage = 0;
		unsigned int duty = 0;
		unsigned int freq = 0;

		// Edge Select is 0 for Rising, 1 for Falling and is just used to invert the reported pin state
		bool edgeSelect = SpiConfigs[mux_index].edgeSelect;
		bool pullUp = SpiConfigs[mux_index].pullUp;

		// Get values based on index
		if (mux_index == 0)
		{	 // DPI1/SPI1
			DPI1in = !digitalRead(DPI1input);
			state = (DPI1in != edgeSelect); // Current state for SPI1
			SpiConfigs[mux_index].lastState = DPI1in;
			duty = dutyCycle * 10;	// Duty Cycle * 10 (0-1000)
			freq = frequency * 100; // Frequency * 100 (Hz, 1000 = 1000Hz)
		}
		else if (mux_index == 1)
		{ // DPI2/SPI2
			state = (DPI2in != edgeSelect);
			SpiConfigs[mux_index].lastState = DPI2in;
		}
		else if (mux_index == 2)
		{ // DPI3/SPI3
			state = (DPI3in != edgeSelect);
			SpiConfigs[mux_index].lastState = DPI3in;
		}
		else if (mux_index == 3)
		{ // DPI4/SPI4
			state = (DPI4in != edgeSelect);
			SpiConfigs[mux_index].lastState = DPI4in;
		}

		// Fake the voltage based off state so reported values behave logically
		voltage = state ? 5000 : 0;

		// Byte 0: Mux ID (3=SPI) [7-5] and Mux Index [3-0]
		DPIdata[0] = (MUX_ID_SPI << 5) | (mux_index & 0x0F);

		// Byte 1: State [0]
		DPIdata[1] |= (state << 0);

		// Byte 2, 3: Voltage (mV, 16-bit)
		DPIdata[2] = (byte)(voltage >> 8); // MSB
		DPIdata[3] = (byte)voltage;		   // LSB

		// Byte 4, 5: Duty Cycle (%, 1000 = 100.0%) (Only non-zero for DPI1)
		DPIdata[4] = (byte)(duty >> 8); // MSB
		DPIdata[5] = (byte)duty;		// LSB

		// Byte 6, 7: Frequency (Hz, 1000 = 1000Hz) (Only non-zero for DPI1)
		DPIdata[6] = (byte)(freq >> 8); // MSB
		DPIdata[7] = (byte)freq;		// LSB

		SendCANMessage(DPIsendCANAddress, 8, DPIdata);
	}
}

/**
 * @brief Sends AVI and SPI Status messages (0x330, 0x332, 0x333) at 100Hz.
 */
void SendAnalogAndSPIStatus()
{

	// AVI Voltage and State (0x330)
	// AVI voltage is scaled 0-5000mV (5V max input from Arduino ADC).
	unsigned int avi_v[4];
	// 0-1023 maps to 0-5000mV
	avi_v[0] = map(analogRead(A0), 0, 1023, 0, 5000);
	avi_v[1] = map(analogRead(A1), 0, 1023, 0, 5000);
	avi_v[2] = map(analogRead(A2), 0, 1023, 0, 5000);
	avi_v[3] = map(analogRead(A3), 0, 1023, 0, 5000);

	// Determine State from defined mv threshold values
	bool avi_state[4];
	for (int i = 0; i < sizeof(avi_state); i++)
	{
		avi_state[i] = false;

		// Determine state only if threshold value is set
		// Low ON mv threshold and high OFF  mv threshold
		if (AviConfigs[i].ON_TH < AviConfigs[i].OFF_TH)
		{
			if (AviConfigs[i].ON_TH != 65535 && avi_v[i] <= AviConfigs[i].ON_TH)
			{
				avi_state[i] = true;
			}
			else if (AviConfigs[i].OFF_TH != 65535 && avi_v[i] >= AviConfigs[i].OFF_TH)
			{
				avi_state[i] = false;
			}
		}
		// High ON mv threshold and low mv OFF threshold
		if (AviConfigs[i].ON_TH > AviConfigs[i].OFF_TH)
		{
			if (AviConfigs[i].ON_TH != 65535 && avi_v[i] >= AviConfigs[i].ON_TH)
			{
				avi_state[i] = true;
			}
			else if (AviConfigs[i].OFF_TH != 65535 && avi_v[i] <= AviConfigs[i].OFF_TH)
			{
				avi_state[i] = false;
			}
		}
	}

	byte AVIdata1[8] = {0};

	// --- AVI 1 PACKING (15-bit Voltage: 0:6 - 1:0) ---
	// Byte 0: Bit 7 = State, Bits 6-0 = Voltage MSBs (7 bits)
	AVIdata1[0] |= (avi_state[0] << 7);
	// Get bits 8-14 of the 15-bit value (MSBs)
	AVIdata1[0] |= (avi_v[0] >> 8) & 0x7F;

	// Byte 1: Bits 0-7 = Voltage LSBs (8 bits)
	// Get bits 0-7 of the 15-bit value (LSBs)
	AVIdata1[1] |= avi_v[0] & 0xFF;

	// --- AVI 2 PACKING (15-bit Voltage: 2:6 - 3:0) ---
	// Byte 2: Bit 7 = State, Bits 6-0 = Voltage MSBs (7 bits)
	AVIdata1[2] |= (avi_state[1] << 7);
	AVIdata1[2] |= (avi_v[1] >> 8) & 0x7F;

	// Byte 3: Bits 0-7 = Voltage LSBs (8 bits)
	AVIdata1[3] |= avi_v[1] & 0xFF;

	// --- AVI 3 PACKING (15-bit Voltage: 4:6 - 5:0) ---
	// Byte 4: Bit 7 = State, Bits 6-0 = Voltage MSBs (7 bits)
	AVIdata1[4] |= (avi_state[2] << 7);
	AVIdata1[4] |= (avi_v[2] >> 8) & 0x7F;

	// Byte 5: Bits 0-7 = Voltage LSBs (8 bits)
	AVIdata1[5] |= avi_v[2] & 0xFF;

	// --- AVI 4 PACKING (15-bit Voltage: 6:6 - 7:0) ---
	// Byte 6: Bit 7 = State, Bits 6-0 = Voltage MSBs (7 bits)
	AVIdata1[6] |= (avi_state[3] << 7);
	AVIdata1[6] |= (avi_v[3] >> 8) & 0x7F;

	// Byte 7: Bits 0-7 = Voltage LSBs (8 bits)
	AVIdata1[7] |= avi_v[3] & 0xFF;

	SendCANMessage(AVIsendCANAddress, 8, AVIdata1);

	// SPI Voltage and State (0x332) - Uses the same 15-bit packing
	byte SPIdata1[8] = {0};

	// SPI 1-4 State - Invert the read state based on the configured edge select for each SPI input
	bool spi_state[4];
	spi_state[0] = (!digitalRead(DPI1input) != SpiConfigs[0].edgeSelect);
	spi_state[1] = (!digitalRead(DPI2input) != SpiConfigs[1].edgeSelect);
	spi_state[2] = (!digitalRead(DPI3input) != SpiConfigs[2].edgeSelect);
	spi_state[3] = (!digitalRead(DPI4input) != SpiConfigs[3].edgeSelect);

	// SPI 1-4 Voltage (Fake values based off state, 5000mV if true, 0mV if false)
	unsigned int spi_v[4];
	spi_v[0] = spi_state[0] ? 5000 : 0;
	spi_v[1] = spi_state[1] ? 5000 : 0;
	spi_v[2] = spi_state[2] ? 5000 : 0;
	spi_v[3] = spi_state[3] ? 5000 : 0;

	// --- SPI 1 PACKING (15-bit Voltage: 0:6 - 1:0) ---
	SPIdata1[0] |= (spi_state[0] << 7);
	SPIdata1[0] |= (spi_v[0] >> 8) & 0x7F;
	SPIdata1[1] |= spi_v[0] & 0xFF;

	// --- SPI 2 PACKING (15-bit Voltage: 2:6 - 3:0) ---
	SPIdata1[2] |= (spi_state[1] << 7);
	SPIdata1[2] |= (spi_v[1] >> 8) & 0x7F;
	SPIdata1[3] |= spi_v[1] & 0xFF;

	// --- SPI 3 PACKING (15-bit Voltage: 4:6 - 5:0) ---
	SPIdata1[4] |= (spi_state[2] << 7);
	SPIdata1[4] |= (spi_v[2] >> 8) & 0x7F;
	SPIdata1[5] |= spi_v[2] & 0xFF;

	// --- SPI 4 PACKING (15-bit Voltage: 6:6 - 7:0) ---
	SPIdata1[6] |= (spi_state[3] << 7);
	SPIdata1[6] |= (spi_v[3] >> 8) & 0x7F;
	SPIdata1[7] |= spi_v[3] & 0xFF;

	SendCANMessage(SPIsendCANAddress1, 8, SPIdata1);

	// SPI Frequency (0x333)
	byte SPIdata2[8] = {0};

	// Calculate frequency for DPI1 (SPI1)
	unsigned long currentMicros = micros();
	noInterrupts();
	unsigned long period = highTime + lowTime;
	unsigned int frequency_dpi1 = (period > 0) ? (1000000UL / period) : 0;
	if (currentMicros - lastInterruptTime > timeoutInterval)
		frequency_dpi1 = 0;
	interrupts();

	// Conversion: 1 = 0.25Hz (So actual frequency * 4 = raw value)
	unsigned int raw_freq_dpi1 = frequency_dpi1 * 4;

	// SPI 1 Freq (16-bit: 0:7 - 1:0)
	SPIdata2[0] = (byte)(raw_freq_dpi1 >> 8); // MSB
	SPIdata2[1] = (byte)raw_freq_dpi1;		  // LSB

	// SPI 2, 3, 4 Freq are 0 for all other DPIs (as per user request)
	// SPIdata2[2-7] remain 0 (default initialized)

	SendCANMessage(SPIsendCANAddress2, 8, SPIdata2);
}

/**
 * @brief Sends HBO status data (Voltage, Load %, Current) via the new 0x6AC message.
 */
void SendHalfBridgeStatus()
{
	byte HBOdata[8] = {0};

	// HBO Voltage is typically battery voltage. Using the 0-10V scale of AVI for system voltage indication.
	unsigned int hbo_v[4];
	// HBO Voltage is 12000mV max (12.000V). Using A0-A3 reading scaled to 12V max as a placeholder.
	hbo_v[0] = map(analogRead(A0), 0, 1023, 0, 12000);
	hbo_v[1] = map(analogRead(A1), 0, 1023, 0, 12000);
	hbo_v[2] = map(analogRead(A2), 0, 1023, 0, 12000);
	hbo_v[3] = map(analogRead(A3), 0, 1023, 0, 12000);

	// For a simpler implementation (all 4 HBO status in 4 sequential messages):
	for (int mux_index = 0; mux_index < 4; mux_index++)
	{
		// Reset buffer
		for (int i = 0; i < 8; i++)
			HBOdata[i] = 0;

		// Set status defaults
		byte retry_count = 0; // Placeholder
		byte pin_state = 0;	  // 0 = operational (Placeholder)
		unsigned int voltage = hbo_v[mux_index];
		byte load_percent = 0;
		byte hs_current = 0; // High side current (Placeholder 8-bit)

		// Calculate Load % from Duty Cycle (Map 0-1000 to 0-100)
		if (mux_index == 0)
			load_percent = (DPO1duty / 10);
		else if (mux_index == 1)
			load_percent = (DPO2duty / 10);
		else if (mux_index == 2)
			load_percent = (DPO3duty / 10);
		else if (mux_index == 3)
			load_percent = (DPO4duty / 10);

		// Byte 0: Mux ID (2=HBO) [7-5] and Mux Index [3-0]
		HBOdata[0] = (MUX_ID_HBO << 5) | (mux_index & 0x0F);

		// Byte 1: Retry Count [7-3] and Pin State [2-0]
		HBOdata[1] |= (retry_count << 3) & 0xF8; // Bits 7-3
		HBOdata[1] |= pin_state & 0x07;			 // Bits 2-0

		// Byte 2, 3: Half Bridge Voltage (mV, 16-bit, 12000=12.000V)
		HBOdata[2] = (byte)(voltage >> 8); // MSB
		HBOdata[3] = (byte)voltage;		   // LSB

		// Byte 4: Load (%)
		HBOdata[4] = load_percent;

		// Byte 5: Reserved (0, already initialized)

		// Byte 6, 7: HS Current (8-bit unsigned)
		HBOdata[6] = hs_current;
		HBOdata[7] = 0; // Reserved

		SendCANMessage(HBOCStatusCANAddress, 8, HBOdata);
	}
}

/**
 * @brief Sends Box Status message (BASE_ID + 5) with firmware version (configured at beginning) and fixed "all ok" status flag.
 */
void SendBoxStatus()
{
	uint8_t bootMajor = 0;
	bootMajor |= ((fwVersion.bootVersion & 0x1F) << 3); // Boot Version -- (1:7 - 1:3 - 5 bits)
	bootMajor |= (fwVersion.major & 0x03);				// Major Version -- (1:1 - 1:0 - 2 bits)

	// Build Status Message
	byte StatusCanData[8] = {0};
	//
	StatusCanData[0] = 0x10U;			  // Status: In Firmware, Report No USB Conencted and No CAN ID Conflict
	StatusCanData[1] = bootMajor;		  // Boot Version & Firmware Major Version
	StatusCanData[2] = fwVersion.minor;	  // Firmware Version Minor
	StatusCanData[3] = fwVersion.bugfix;  // Firmware Version Bugfix
	StatusCanData[4] = fwVersion.release; // Firmware Version Release marker

	SendCANMessage(BoxInfoCANAddress, sizeof(StatusCanData), StatusCanData);
}

// /**
//  * @brief Sends Box Diagnostic message (BASE_ID + 6) with the device serial number on Mux ID 5.
//  */
// void SendBoxDiag()
// {
// 	uint32_t onTimeSeconds = (millis() / 1000); // Seconds

// 	////////////////////////////////////////////////
// 	// MUX ID 0: NOT SENT - Power Source, Main Rail Voltages
// 	// uint8_t boxDiag0CanData[8];
// 	// boxDiag0CanData[0] = 0x00; // Mux ID = 4

// 	// // IO16 Power Source - 0 - CAN Power
// 	// boxDiag0CanData[1] = 0x00;

// 	// // Main & Protected Rail Voltage , big-endian.
// 	// boxDiag0CanData[2] = static_cast<uint8_t>(batVoltageMv >> 8);
// 	// boxDiag0CanData[3] = static_cast<uint8_t>(batVoltageMv & 0xFF);

// 	// // Protected Rail voltage, big-endian.
// 	// boxDiag0CanData[4] = static_cast<uint8_t>(batVoltageMv >> 8);
// 	// boxDiag0CanData[5] = static_cast<uint8_t>(batVoltageMv & 0xFF);

// 	// // Unused
// 	// boxDiag0CanData[6] = 0x00;
// 	// boxDiag0CanData[7] = 0x00;

// 	// SendCANMessage(BoxDiagCANAddress, 8, boxDiag0CanData);


// 	////////////////////////////////////////////////
// 	// MUX ID 4: Box Diagnostic (Voltage, Runtime and HBO Temp Info)
// 	// uint8_t boxDiag4CanData[8];
// 	// boxDiag4CanData[0] = 0x04; // Mux ID = 4

// 	// // Bytes 1 and 7 are not defined, Initialise them to zero unless
// 	// boxDiag4CanData[1] = 0x00;

// 	// // Battery voltage, big-endian.
// 	// boxDiag4CanData[2] = static_cast<uint8_t>(batVoltageMv >> 8);
// 	// boxDiag4CanData[3] = static_cast<uint8_t>(batVoltageMv & 0xFF);

// 	// // On-time in seconds, big-endian.
// 	// const uint16_t encodedOnTime = static_cast<uint16_t>(onTimeSeconds);

// 	// boxDiag4CanData[4] = static_cast<uint8_t>(encodedOnTime >> 8);
// 	// boxDiag4CanData[5] = static_cast<uint8_t>(encodedOnTime & 0xFF);

// 	// // Pack four 2-bit temperature states into byte 6.
// 	// // Set everything to 0 - 'OK'
// 	// boxDiag4CanData[6] =
// 	// 	((0x00 & 0x03U) << 6) |
// 	// 	((0x00 & 0x03U) << 4) |
// 	// 	((0x00 & 0x03U) << 2) |
// 	// 	((0x00 & 0x03U) << 0);

// 	// boxDiag4CanData[7] = 0x00;

// 	// SendCANMessage(BoxDiagCANAddress, 8, boxDiag4CanData);

// 	////////////////////////////////////////////////
// 	// MUX ID 5: Box Diagnostic Message (Serial Number)
// 	// Send the generated serial number
// 	// uint8_t serialNumberCanData[8] = {
// 	// 	0x05, // Byte 0: Mux ID 5
// 	// 	0x00, // Byte 1: reserved/unknown
// 	// 	deviceInfo.serialBytes[0],
// 	// 	deviceInfo.serialBytes[1],
// 	// 	deviceInfo.serialBytes[2],
// 	// 	deviceInfo.serialBytes[3],
// 	// 	deviceInfo.serialBytes[4],
// 	// 	deviceInfo.serialBytes[5]};

// 	// SendCANMessage(BoxDiagCANAddress, 8, serialNumberCanData);
// }

// ------ DEBUG ------
void printDeviceInfo()
{
	Serial.println(F("--------"));
	Serial.println(F("Device Info"));

	Serial.print(F("Serial: "));
	for (uint8_t i = 0; i < sizeof(deviceInfo.serialBytes); ++i)
	{
		if (deviceInfo.serialBytes[i] < 0x10)
		{
			Serial.print('0');
		}
		Serial.print(deviceInfo.serialBytes[i], HEX);
	}
	Serial.println("");

	Serial.print(F("Box Mode: "));
	Serial.println(deviceInfo.boxMode ? "Box B" : "Box A");

	char versionString[40];
	getFirmwareVersion(versionString, sizeof(versionString));
	Serial.print(F("Firmware: "));
	Serial.println(versionString);

	Serial.println(F("CAN TX Retries / Failures: "));
	Serial.print(canTxRetries);
	Serial.print(F(" / "));
	Serial.println(canTxFailures);

	Serial.println(F("--------"));
}

void printHBOInfo()
{
	Serial.println(F("--------"));
	Serial.print(F("HBO1 Duty: "));
	Serial.println(DPO1duty);
	Serial.print(F("HBO1 Freq: "));
	Serial.println(DPO1freq);
	Serial.print(F("HBO1 Safe State: "));
	Serial.println(safeStateDPO1);
	Serial.print(F("HBO1 Active State: "));
	Serial.println(activeStateDPO1 == 0 ? "LOW" : "HIGH");
	Serial.print(F("HBO1 Last Message (ms ago): "));
	Serial.println((millis() - DPOlastMessageTime[0]));

	Serial.println(F("--------"));
	Serial.print(F("HBO2 Duty: "));
	Serial.println(DPO2duty);
	Serial.print(F("HBO2 Freq: "));
	Serial.println(DPO2freq);
	Serial.print(F("HBO2 Safe State: "));
	Serial.println(safeStateDPO2);
	Serial.print(F("HBO2 Active State: "));
	Serial.println(activeStateDPO2 == 0 ? "LOW" : "HIGH");
	Serial.print(F("HBO2 Last Message (ms ago): "));
	Serial.println((millis() - DPOlastMessageTime[1]));

	Serial.println(F("--------"));
	Serial.print(F("HBO3 Duty: "));
	Serial.println(DPO3duty);
	Serial.print(F("HBO3 Freq: "));
	Serial.println(DPO3freq);
	Serial.print(F("HBO3 Safe State: "));
	Serial.println(safeStateDPO3);
	Serial.print(F("HBO3 Active State: "));
	Serial.println(activeStateDPO3 == 0 ? "LOW" : "HIGH");
	Serial.print(F("HBO3 Last Message (ms ago): "));
	Serial.println((millis() - DPOlastMessageTime[2]));

	Serial.println(F("--------"));
	Serial.print(F("HBO4 Duty: "));
	Serial.println(DPO4duty);
	Serial.print(F("HBO4 Freq: "));
	Serial.println(DPO4freq);
	Serial.print(F("HBO4 Safe State: "));
	Serial.println(safeStateDPO4);
	Serial.print(F("HBO4 Active State: "));
	Serial.println(activeStateDPO4 == 0 ? "LOW" : "HIGH");
	Serial.print(F("HBO4 Last Message (ms ago): "));
	Serial.println((millis() - DPOlastMessageTime[3]));
	Serial.println(F("--------"));
}

void printAVIInfo()
{
	// AVi1
	Serial.println(F("--------"));
	Serial.println(F("AVI Voltages (mV, 5V Scale): "));
	Serial.print(F("AVI1: "));
	Serial.print(map(analogRead(A0), 0, 1023, 0, 5000));
	Serial.print(F(" || ON OFF Threshold: "));
	Serial.print(AviConfigs[0].ON_TH);
	Serial.print(F(" / "));
	Serial.println(AviConfigs[0].OFF_TH);

	// AVI2
	Serial.print(F("AVI2: "));
	Serial.print(map(analogRead(A1), 0, 1023, 0, 5000));
	Serial.print(F(" || ON OFF Threshold: "));
	Serial.print(AviConfigs[1].ON_TH);
	Serial.print(F(" / "));
	Serial.println(AviConfigs[1].OFF_TH);

	// AVI3
	Serial.print(F("AVI3: "));
	Serial.print(map(analogRead(A2), 0, 1023, 0, 5000));
	Serial.print(F(" || ON OFF Threshold: "));
	Serial.print(AviConfigs[2].ON_TH);
	Serial.print(F(" / "));
	Serial.println(AviConfigs[2].OFF_TH);

	// AVI4
	Serial.print(F("AVI4: "));
	Serial.print(map(analogRead(A3), 0, 1023, 0, 5000));
	Serial.print(F(" || ON OFF Threshold: "));
	Serial.print(AviConfigs[3].ON_TH);
	Serial.print(F(" / "));
	Serial.println(AviConfigs[3].OFF_TH);
	Serial.println(F("--------"));
}

void printSPIInfo()
{
	Serial.println(F("--------"));

	// Print each SPI config on a single line
	for (int i = 0; i < 4; i++)
	{
		Serial.print(F("SPI"));
		Serial.print(i + 1);
		Serial.print(F(", EdgeSelect: "));
		Serial.print(SpiConfigs[i].edgeSelect ? "Rising" : "Falling");
		Serial.print(F(", PullUp: "));
		Serial.print(SpiConfigs[i].pullUp ? "Enabled" : "Disabled");
		Serial.print(F(", LastState: "));
		Serial.println(SpiConfigs[i].lastState ? "On" : "Off");
	}

	Serial.println(F("--------"));
}

void debugPrint()
{
	printHBOInfo();
	printAVIInfo();
	printSPIInfo();

	noInterrupts();
	Serial.print(F("DPI1 Freq (Hz): "));
	Serial.println((highTime + lowTime > 0) ? (1000000UL / (highTime + lowTime)) : 0);
	interrupts();
	
	printDeviceInfo();
}