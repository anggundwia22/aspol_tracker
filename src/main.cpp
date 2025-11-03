#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <RTClib.h>
#include <TinyGPSPlus.h>

// Pin Definitions
#define RXD2 16
#define TXD2 17
#define SERIAL_BUFFER_SIZE 100 // Reduced buffer size

#define BUZZER_PIN 27 // Buzzer for GPS alerts

// Add circular buffer for flow readings
#define PRESSURE_HISTORY_SIZE 10

#define FLOW_SENSOR_PIN 14
volatile unsigned long pulseCount = 0;
float flowRate = 0.0;
const float calibrationFactor = 4.5; // Adjust based on sensor specs

unsigned long lastLogTime = 0; // Changed to unsigned long and initialized to 0
struct FlowHistory
{
    float readings[PRESSURE_HISTORY_SIZE];
    int index = 0;
    int count = 0;
};
FlowHistory flowHistory;
void logGPSDataFlow(float flow);
// float flowA = 0.00, flowB = 0.00, flowC = 0.00;  // Initialize ALL variables!

// Add variables to prevent duplicate logging
float lastLoggedFlowRate = -1.0;
float lastLoggedAverageFlow = -1.0;

// Global Objects
WebServer server(80);
RTC_DS3231 rtc;
TinyGPSPlus gps;
HardwareSerial neo6m(2);
void handlePressure();
void handleTimeTemp();
void saveConfig();
void handleDownloadGPSLog();
void handleDeleteGPSLog();
void handleDownloadGPSTrack();
void handleDeleteGPSTrack();

// Optimized circular buffer for serial messages
struct LogMessage
{
    unsigned long timestamp;
    char message[80]; // Fixed size message buffer
};

LogMessage serialBuffer[SERIAL_BUFFER_SIZE];
int serialBufferIndex = 0;
int totalMessages = 0;

// Update Config structure to use integer device name
struct Config
{
    char ssid[32] = "Aspol Tracker";
    char password[32] = "sulungresearch";
    int deviceName = 1;               // Changed to integer with default value 1
    char currentSensor[10] = "YF401"; // Default to YF401 Flow Sensor
    float flowThreshold = 20.0;       // Default 20%
    uint32_t trackLogInterval = 300;  // Track log interval
};

void IRAM_ATTR pulseISR()
{
    pulseCount++;
}

Config currentConfig;
bool littleFSInitialized = false;
bool rtcInitialized = false;

// Function to generate filenames based on device name
String getFlowLogFilename()
{
    return "/flow_log_" + String(currentConfig.deviceName) + ".csv";
}

String getTrackLogFilename()
{
    return "/gps_track_" + String(currentConfig.deviceName) + ".csv";
}

void loadConfig(); // Forward declaration

/// Serial logging function
void serialPrintln(const char *message)
{
    Serial.println(message);

    // Store in buffer
    serialBuffer[serialBufferIndex].timestamp = millis();
    strncpy(serialBuffer[serialBufferIndex].message, message, sizeof(serialBuffer[0].message) - 1);
    serialBuffer[serialBufferIndex].message[sizeof(serialBuffer[0].message) - 1] = '\0';

    serialBufferIndex = (serialBufferIndex + 1) % SERIAL_BUFFER_SIZE;
    if (totalMessages < SERIAL_BUFFER_SIZE)
        totalMessages++;
}

// Initialization functions
void initRTC()
{
    Wire.begin();
    if (!rtc.begin())
    {
        serialPrintln("RTC not found");
        rtcInitialized = false;
    }
    else
    {
        rtcInitialized = true;
        if (rtc.lostPower())
        {
            serialPrintln("RTC lost power, setting time!");
            rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        }
        serialPrintln("RTC initialized successfully");
    }
}

// GPS initialization with proper startup sequence
void initGPS()
{
    serialPrintln("Initializing GPS...");

    // Initialize serial port for GPS
    neo6m.begin(9600, SERIAL_8N1, RXD2, TXD2);

    // Give GPS module time to boot up
    serialPrintln("Waiting for GPS module to boot...");
    delay(1000);

    // Flush any existing data in the buffer
    while (neo6m.available() > 0)
    {
        neo6m.read();
    }

    serialPrintln("GPS serial initialized");

    // Wait additional time for GPS to stabilize and start receiving satellite signals
    serialPrintln("Waiting for GPS to acquire satellites...");
    delay(2000);

    // Clear any remaining data
    while (neo6m.available() > 0)
    {
        neo6m.read();
    }

    serialPrintln("GPS initialization complete");
}

void initLittleFS()
{
    if (!LittleFS.begin(true))
    {
        serialPrintln("LittleFS Mount Failed");
        littleFSInitialized = false;
        return;
    }

    littleFSInitialized = true;

    // Create config file if it doesn't exist
    if (!LittleFS.exists("/config.txt"))
    {
        serialPrintln("Creating new config file");
        saveConfig(); // Save default configuration
    }

    loadConfig();
    serialPrintln("LittleFS initialized successfully");
}

void loadConfig()
{
    if (!LittleFS.exists("/config.txt"))
    {
        serialPrintln("No config file found, using defaults");
        return;
    }

    File configFile = LittleFS.open("/config.txt", "r");
    if (!configFile)
    {
        serialPrintln("Failed to open config file");
        return;
    }

    // Read values with proper error checking
    String ssid = configFile.readStringUntil('\n');
    String password = configFile.readStringUntil('\n');
    int deviceName = configFile.parseInt(); // Read as integer
    configFile.readStringUntil('\n');       // Read newline after deviceName
    String currentSensor = configFile.readStringUntil('\n');
    float flowThreshold = configFile.parseFloat();
    uint32_t trackLogInterval = configFile.parseInt();

    // Clear any remaining newline characters
    while (configFile.available())
        configFile.read();

    // Apply loaded values
    ssid.trim();
    password.trim();
    currentSensor.trim();

    ssid.toCharArray(currentConfig.ssid, sizeof(currentConfig.ssid));
    password.toCharArray(currentConfig.password, sizeof(currentConfig.password));
    if (deviceName > 0)
        currentConfig.deviceName = deviceName; // Validate positive integer
    currentSensor.toCharArray(currentConfig.currentSensor, sizeof(currentConfig.currentSensor));

    if (trackLogInterval == 0)
        currentConfig.trackLogInterval = 300;
    else
        currentConfig.trackLogInterval = trackLogInterval;

    if (flowThreshold > 0)
        currentConfig.flowThreshold = flowThreshold;

    configFile.close();
    serialPrintln("Configuration loaded from LittleFS");
}

void saveConfig()
{
    File configFile = LittleFS.open("/config.txt", "w");
    if (!configFile)
    {
        serialPrintln("Failed to open config file for writing");
        return;
    }

    configFile.println(currentConfig.ssid);
    configFile.println(currentConfig.password);
    configFile.println(currentConfig.deviceName); // Save as integer
    configFile.println(currentConfig.currentSensor);
    configFile.println(currentConfig.flowThreshold);
    configFile.println(currentConfig.trackLogInterval);

    configFile.close();
    serialPrintln("Configuration saved to LittleFS");
}

void setupWiFi()
{
    WiFi.softAP(currentConfig.ssid, currentConfig.password);
    IPAddress IP = WiFi.softAPIP();
    char ipMsg[50];
    snprintf(ipMsg, sizeof(ipMsg), "AP IP address: %d.%d.%d.%d", IP[0], IP[1], IP[2], IP[3]);
    serialPrintln(ipMsg);
}

void logGPSTrackData()
{
    if (!littleFSInitialized || !gps.location.isValid())
        return;

    DateTime now = rtc.now();
    String trackFilename = getTrackLogFilename();
    bool newFile = !LittleFS.exists(trackFilename);
    File file = LittleFS.open(trackFilename, "a");
    if (file)
    {
        if (newFile)
        {
            file.println("Date,Time,Latitude,Longitude,Satellites");
        }
        file.printf("%02d/%02d/%04d,%02d:%02d:%02d,%.6f,%.6f,%d\n",
                    now.day(), now.month(), now.year(),
                    now.hour(), now.minute(), now.second(),
                    gps.location.lat(), gps.location.lng(),
                    gps.satellites.value());
        file.close();
    }
}

// Web handlers
void handleSerial()
{
    String logs;
    logs.reserve(SERIAL_BUFFER_SIZE * 100); // Pre-allocate space

    int start = (serialBufferIndex - totalMessages + SERIAL_BUFFER_SIZE) % SERIAL_BUFFER_SIZE;
    for (int i = 0; i < totalMessages; i++)
    {
        int index = (start + i) % SERIAL_BUFFER_SIZE;
        logs += String(serialBuffer[index].timestamp);
        logs += ": ";
        logs += serialBuffer[index].message;
        logs += "\n";
    }

    server.send(200, "text/plain", logs);
}

String getFileList()
{
    if (!littleFSInitialized)
        return "<p>LittleFS not available</p>";

    String html;
    html.reserve(1024); // Pre-allocate space
    html = "<h2>LittleFS Files</h2><table>";
    html += "<tr><th>File Name</th><th>Size</th><th>Actions</th></tr>";

    File root = LittleFS.open("/");
    File file = root.openNextFile();
    while (file)
    {
        String fileName = String(file.name());
        html += "<tr><td>" + fileName + "</td>";
        html += "<td>" + String(file.size()) + " bytes</td>";
        html += "<td>";
        html += "<a href='/download?file=" + fileName + "'>Download</a> | ";
        html += "<a href='/delete?file=" + fileName + "' onclick='return confirm(\"Delete " + fileName + "?\")'>Delete</a>";
        html += "</td></tr>";
        file.close();
        file = root.openNextFile();
    }

    html += "</table>";
    return html;
}

void handleDownload()
{
    String fileName = server.arg("file");
    if (!LittleFS.exists("/" + fileName))
    {
        server.send(404, "text/plain", "File not found");
        return;
    }

    File file = LittleFS.open("/" + fileName, "r");
    if (!file)
    {
        server.send(500, "text/plain", "Failed to open file");
        return;
    }

    server.sendHeader("Content-Type", "application/octet-stream");
    server.sendHeader("Content-Disposition", "attachment; filename=" + fileName);
    server.sendHeader("Connection", "close");

    uint8_t buf[1024];
    size_t bytesRead;
    while ((bytesRead = file.read(buf, sizeof(buf))) > 0)
    {
        server.sendContent((char *)buf, bytesRead);
    }

    file.close();
}

void handleDelete()
{
    String fileName = server.arg("file");
    if (LittleFS.remove("/" + fileName))
    {
        server.sendHeader("Location", "/");
        server.send(303);
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete file");
    }
}

void handleConfig()
{
    if (server.method() == HTTP_POST)
    {
        // Handle sensor configuration
        server.arg("sensorType").toCharArray(currentConfig.currentSensor, sizeof(currentConfig.currentSensor));

        currentConfig.flowThreshold = server.arg("flowThreshold").toFloat();
        currentConfig.trackLogInterval = server.arg("trackLogInterval").toInt();

        // Handle other parameters
        strncpy(currentConfig.ssid, server.arg("ssid").c_str(), sizeof(currentConfig.ssid));
        if (server.arg("password").length() > 0)
        {
            strncpy(currentConfig.password, server.arg("password").c_str(),
                    sizeof(currentConfig.password));
        }

        // Handle device name as integer
        int newDeviceName = server.arg("deviceName").toInt();
        if (newDeviceName > 0)
        {
            currentConfig.deviceName = newDeviceName;
        }

        saveConfig(); // Save to LittleFS
        setupWiFi();  // Restart AP with new config

        server.sendHeader("Location", "/");
        server.send(303);
    }
}

void handleDateTime()
{
    if (server.method() == HTTP_POST && rtcInitialized)
    {
        String dateTimeStr = server.arg("datetime");

        int year = dateTimeStr.substring(0, 4).toInt();
        int month = dateTimeStr.substring(5, 7).toInt();
        int day = dateTimeStr.substring(8, 10).toInt();
        int hour = dateTimeStr.substring(11, 13).toInt();
        int minute = dateTimeStr.substring(14, 16).toInt();

        DateTime newDateTime(year, month, day, hour, minute, 0);
        rtc.adjust(newDateTime);

        char timeMsg[50];
        snprintf(timeMsg, sizeof(timeMsg), "Time updated to: %04d-%02d-%02d %02d:%02d:00",
                 year, month, day, hour, minute);
        serialPrintln(timeMsg);
    }

    server.sendHeader("Location", "/");
    server.send(303);
}

void handleRoot()
{
    String html;
    html.reserve(4096);

    // HTML Start and Head
    html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='utf-8'>";
    html += "<title>Aspol Tracker</title>";

    // CSS Styles
    html += "<style>";
    html += "body {";
    html += "    font-family: Arial, sans-serif;";
    html += "    max-width: 800px;";
    html += "    margin: auto;";
    html += "    padding: 20px;";
    html += "    background-color: #f5f5f5;";
    html += "}";
    html += "h1, h2 {";
    html += "    color: #333;";
    html += "    border-bottom: 2px solid #ddd;";
    html += "    padding-bottom: 10px;";
    html += "}";
    html += "table {";
    html += "    width: 100%;";
    html += "    border-collapse: collapse;";
    html += "    margin-bottom: 20px;";
    html += "    background-color: white;";
    html += "    box-shadow: 0 1px 3px rgba(0,0,0,0.1);";
    html += "}";
    html += "th, td {";
    html += "    border: 1px solid #ddd;";
    html += "    padding: 12px;";
    html += "    text-align: left;";
    html += "}";
    html += "th { background-color: #f8f9fa; font-weight: bold; }";
    html += "input, select {";
    html += "    width: 100%;";
    html += "    padding: 8px;";
    html += "    margin: 5px 0;";
    html += "    border: 1px solid #ddd;";
    html += "    border-radius: 4px;";
    html += "    box-sizing: border-box;";
    html += "}";
    html += "input[type='submit'] {";
    html += "    background-color: #007bff;";
    html += "    color: white;";
    html += "    border: none;";
    html += "    padding: 10px;";
    html += "    cursor: pointer;";
    html += "    font-weight: bold;";
    html += "}";
    html += "input[type='submit']:hover { background-color: #0056b3; }";
    html += "#serialMonitor {";
    html += "    background: #f8f8f8;";
    html += "    padding: 15px;";
    html += "    font-family: monospace;";
    html += "    height: 200px;";
    html += "    overflow-y: auto;";
    html += "    margin: 10px 0;";
    html += "    white-space: pre;";
    html += "    border: 1px solid #ddd;";
    html += "    border-radius: 4px;";
    html += "}";
    html += "#sensorData {";
    html += "    background: #f0f8ff;";
    html += "    padding: 20px;";
    html += "    margin: 20px 0;";
    html += "    border-radius: 8px;";
    html += "    box-shadow: 0 2px 4px rgba(0,0,0,0.1);";
    html += "}";
    html += ".status-card {";
    html += "    background: white;";
    html += "    padding: 15px;";
    html += "    margin: 10px 0;";
    html += "    border-radius: 8px;";
    html += "    box-shadow: 0 2px 4px rgba(0,0,0,0.1);";
    html += "}";
    html += "</style>";

    // JavaScript
    html += "<script>";
    html += "function updateData() {";
    html += "    fetch('/pressure')";
    html += "        .then(response => response.json())";
    html += "        .then(data => {";
    html += "            document.getElementById('currentValue').textContent = data.current.toFixed(2);";
    html += "            document.getElementById('avgValue').textContent = data.average.toFixed(2);";
    html += "            document.getElementById('threshold').textContent = data.threshold.toFixed(2);";
    html += "            const valueElement = document.getElementById('currentValue').parentElement;";
    html += "            valueElement.style.backgroundColor = data.current > data.threshold ? '#ffebee' : '';";
    html += "        });";
    html += "    fetch('/serial')";
    html += "        .then(response => response.text())";
    html += "        .then(data => {";
    html += "            const monitor = document.getElementById('serialMonitor');";
    html += "            monitor.textContent = data;";
    html += "            monitor.scrollTop = monitor.scrollHeight;";
    html += "        });";
    html += "    fetch('/timeTemp')";
    html += "        .then(response => response.json())";
    html += "        .then(data => {";
    html += "            document.getElementById('time').textContent = data.time;";
    html += "            if(data.temperature) {";
    html += "                document.getElementById('temperature').textContent = data.temperature + ' °C';";
    html += "            }";
    html += "        });";
    html += "}";
    html += "setInterval(updateData, 1000);";
    html += "document.addEventListener('DOMContentLoaded', function() {";
    html += "    updateData();";
    html += "    document.querySelector('[name=\"sensorType\"]').addEventListener('change', function() {";
    // html += "        document.getElementById('pressureRow').style.display = (this.value === 'BMP') ? 'table-row' : 'none';";
    html += "        document.getElementById('flowRow').style.display = (this.value === 'YF401') ? 'table-row' : 'none';";
    html += "    });";
    html += "});";
    html += "</script>";
    html += "</head>";

    // Body Content
    html += "<body>";
    html += "<h1>Aspol Tracker Status (Device: " + String(currentConfig.deviceName) + ")</h1>";

    // Sensor Data Section
    html += "<div id='sensorData'>";
    html += "<h2>Sensor Monitoring</h2>";
    html += "<table>";
    html += "<tr><th>Current Value</th><td><span id='currentValue'>0.00</span></td></tr>";
    html += "<tr><th>Average Value</th><td><span id='avgValue'>0.00</span></td></tr>";
    html += "<tr><th>Threshold Level</th><td><span id='threshold'>0.00</span></td></tr>";
    html += "</table>";
    html += "</div>";

    // Device Status Section
    html += "<div class='status-card'>";
    html += "<h2>Device Status</h2><table>";

    // Time Status
    if (rtcInitialized)
    {
        html += "<tr><th>Current Time</th><td><span id='time'>Loading...</span></td></tr>";
    }
    else
    {
        html += "<tr><th>Time</th><td>RTC Not Initialized</td></tr>";
    }

    // GPS Status
    char gpsMsgWeb[100];
    html += "<tr><th>GPS Status</th><td>";
    if (gps.location.isValid())
    {
        html += "LAT: " + String(gps.location.lat(), 6) + "| LNG:" + String(gps.location.lng(), 6) + "| SAT:" + String(gps.satellites.value());
    }
    else
    {
        html += "No Valid GPS Data";
    }
    html += "</td></tr></table></div>";

    html += "<div class='status-card'>";
    html += "<h2>GPS Log Management</h2>";
    html += "<p>Main Log: ";
    html += "<a href='/download_gps_log'><button>Download</button></a> ";
    html += "<a href='/delete_gps_log' onclick='return confirm(\"Delete main GPS log?\")'><button>Delete</button></a>";
    html += "</p><p>Track Log: ";
    html += "<a href='/download_gps_track'><button>Download</button></a> ";
    html += "<a href='/delete_gps_track' onclick='return confirm(\"Delete GPS track log?\")'><button>Delete</button></a>";
    html += "</p></div>";

    // Serial Monitor Section
    html += "<div class='status-card'>";
    html += "<h2>Serial Monitor</h2>";
    html += "<div id='serialMonitor'></div>";
    html += "</div>";

    // LittleFS Files Section
    html += "<div class='status-card'>";
    html += getFileList();
    html += "</div>";

    // RTC Configuration Section
    html += "<div class='status-card'>";
    html += "<h2>RTC Configuration</h2>";
    html += "<form method='POST' action='/datetime'>";
    html += "<table><tr><th>Set Date & Time</th><td>";
    html += "<input type='datetime-local' name='datetime' required></td></tr>";
    html += "<tr><td colspan='2'><input type='submit' value='Update DateTime'></td></tr></table>";
    html += "</form></div>";

    // // Device Configuration Section
    // html += "<div class='status-card'>";
    // html += "<h2>Device Configuration</h2>";
    // html += "<form method='POST' action='/config'><table>";
    // html += "<tr><th>Sensor Type</th><td><select name='sensorType'>";
    // // html += "<option value='BMP'" + String(strcmp(currentConfig.currentSensor, "BMP") == 0 ? " selected" : "") + ">BMP Pressure Sensor</option>";
    // html += "<option value='YF401'" + String(strcmp(currentConfig.currentSensor, "YF401") == 0 ? " selected" : "") + ">YF-401 Flow Meter</option>";
    // html += "</select></td></tr>";
    // // html += "<tr id='pressureRow' style='display:" + String(strcmp(currentConfig.currentSensor, "BMP") == 0 ? "table-row" : "none") + ";'>";
    // // html += "<th>Pressure Threshold (%)</th><td><input type='number' step='0.1' name='pressureThreshold' value='" + String(currentConfig.pressureThreshold) + "'></td></tr>";
    // html += "<tr id='flowRow' style='display:" + String(strcmp(currentConfig.currentSensor, "YF401") == 0 ? "table-row" : "none") + ";'>";
    // html += "<th>Flow Threshold (%)</th><td><input type='number' step='0.1' name='flowThreshold' value='" + String(currentConfig.flowThreshold) + "'></td></tr>";
    // html += "<tr><th>SSID</th><td><input type='text' name='ssid' value='" + String(currentConfig.ssid) + "'></td></tr>";
    // html += "<tr><th>Password</th><td><input type='password' name='password' placeholder='Enter new password'></td></tr>";
    // html += "<tr><th>Device ID</th><td><input type='number' name='deviceName' value='" + String(currentConfig.deviceName) + "' min='1'></td></tr>";
    // html += "<tr><th>Track Log Interval (sec)</th><td><input type='number' name='trackLogInterval' value='" + String(currentConfig.trackLogInterval) + "'></td></tr>";
    // html += "<tr><td colspan='2'><input type='submit' value='Save Configuration'></td></tr></table>";
    // html += "</form></div>";

    // html += "</body></html>";

    // server.send(200, "text/html", html);

    // Device Configuration Section
    html += "<div class='status-card'>";
    html += "<h2>Device Configuration</h2>";
    html += "<form method='POST' action='/config'><table>";

    // Sensor Type (default YF-401, tanpa pilihan)
    html += "<tr><th>Sensor Type</th><td>YF-401 Flow Meter";
    html += "<input type='hidden' name='sensorType' value='YF401'>";
    html += "</td></tr>";

    // Flow Threshold
    html += "<tr id='flowRow'>";
    html += "<th>Flow Threshold (%)</th><td><input type='number' step='0.1' name='flowThreshold' value='" + String(currentConfig.flowThreshold) + "'></td></tr>";

    // WiFi configuration
    html += "<tr><th>SSID</th><td><input type='text' name='ssid' value='" + String(currentConfig.ssid) + "'></td></tr>";
    html += "<tr><th>Password</th><td><input type='password' name='password' placeholder='Enter new password'></td></tr>";

    // Device info
    html += "<tr><th>Device ID</th><td><input type='number' name='deviceName' value='" + String(currentConfig.deviceName) + "' min='1'></td></tr>";
    html += "<tr><th>Track Log Interval (sec)</th><td><input type='number' name='trackLogInterval' value='" + String(currentConfig.trackLogInterval) + "'></td></tr>";

    // Submit
    html += "<tr><td colspan='2'><input type='submit' value='Save Configuration'></td></tr>";

    html += "</table></form></div>";
    html += "</body></html>";

    server.send(200, "text/html", html);
}

void logGPSData(float pressure)
{
    if (!littleFSInitialized || !gps.location.isValid())
        return;

    DateTime now = rtc.now();
    String logFilename = getFlowLogFilename();

    bool newFile = !LittleFS.exists(logFilename);
    File logFile = LittleFS.open(logFilename, "a");
    if (logFile)
    {
        if (newFile)
        {
            logFile.println("DateTime,Latitude,Longitude,Pressure");
        }
        char logEntry[100];
        snprintf(logEntry, sizeof(logEntry), "%02d/%02d/%04d %02d:%02d:%02d,%.6f,%.6f,%.2f\n",
                 now.day(), now.month(), now.year(),
                 now.hour(), now.minute(), now.second(),
                 gps.location.lat(), gps.location.lng(),
                 pressure);
        logFile.print(logEntry);
        logFile.close();

        char message[50];
        snprintf(message, sizeof(message), "Logged data: %.2f hPa", pressure);
        serialPrintln(message);
    }
    else
    {
        serialPrintln("Failed to open log file");
    }
}

void processGPS()
{
    static unsigned long lastBuzzerToggle = 0;
    static bool buzzerState = false;
    static bool gpsWasLocked = false;

    while (neo6m.available() > 0)
    {
        if (gps.encode(neo6m.read()))
        {
            if (gps.location.isUpdated())
            {
                // char message[80];
                // snprintf(message, sizeof(message), "GPS Updated - Satellites: %d", gps.satellites.value());
                // serialPrintln(message);
            }
        }
    }

    // Check GPS lock status
    bool gpsCurrentlyLocked = gps.location.isValid() && gps.satellites.value() >= 3;

    // If GPS status changed from locked to not locked, log it
    if (gpsWasLocked && !gpsCurrentlyLocked)
    {
        serialPrintln("GPS lock lost");
    }
    else if (!gpsWasLocked && gpsCurrentlyLocked)
    {
        serialPrintln("GPS lock acquired");
        digitalWrite(BUZZER_PIN, LOW); // Turn off buzzer when lock is acquired
    }

    // Update previous GPS status
    gpsWasLocked = gpsCurrentlyLocked;

    // Beep the buzzer if no GPS lock or not enough satellites
    if (!gpsCurrentlyLocked)
    {
        // Toggle buzzer every 1 second for alert pattern
        if (millis() - lastBuzzerToggle >= 1000)
        {
            buzzerState = !buzzerState;
            digitalWrite(BUZZER_PIN, buzzerState);
            lastBuzzerToggle = millis();
        }
    }
}

void addFlowReading(float flow)
{
    flowHistory.readings[flowHistory.index] = flow;
    flowHistory.index = (flowHistory.index + 1) % PRESSURE_HISTORY_SIZE;
    if (flowHistory.count < PRESSURE_HISTORY_SIZE)
        flowHistory.count++;
    // flowC = flowB;
    // flowB = flowA;
    // flowA = flow;
}

float calculateAverageFlow()
{
    if (flowHistory.count == 0)
        return 0;
    float sum = 0;
    for (int i = 0; i < flowHistory.count; i++)
        sum += flowHistory.readings[i];
    return sum / flowHistory.count;
}

void checkFlowAndLog()
{
    static unsigned long lastCheckTime = 0;
    unsigned long currentTime = millis();
    unsigned long timeDiff = currentTime - lastCheckTime;
    // unsigned long test1 = 100;

    // Add guard clause for time difference
    if (timeDiff == 0)
        return;

    // if (timeDiff >= 1000)
    // {
    //     detachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN));
    //     flowRate = (pulseCount / calibrationFactor) * (1000.0 / max(timeDiff, test1));
    //     pulseCount = 0;
    //     lastCheckTime = currentTime;
    //     attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseISR, FALLING);

    //     addFlowReading(flowRate);
    // }

    if (timeDiff >= 1000)
    { // setiap 1 detik
        // Ambil dan reset pulseCount secara atomic (tidak detach interrupt)
        noInterrupts(); // atau portENTER_CRITICAL(&timerMux) di ESP32 untuk lebih aman
        unsigned long pulses = pulseCount;
        pulseCount = 0;
        interrupts(); // atau portEXIT_CRITICAL(&timerMux)

        // Hitung flowRate: (pulses / calibrationFactor) * (1000 / timeDiff)
        // Pastikan calibrationFactor sesuai (pulses per liter atau sesuai rumusmu)
        flowRate = (pulses / calibrationFactor) * (1000.0 / (float)max(timeDiff, (unsigned long)100));

        lastCheckTime = currentTime;

        addFlowReading(flowRate); // tetap simpan untuk average
    }

    float averageFlow = calculateAverageFlow();
    float threshold = averageFlow * (1.0 + (currentConfig.flowThreshold / 100.0));

    if (flowRate > 7 && millis() - lastLogTime > 1000)
    {
        // Filter duplicate data - check if current values are different from last logged values
        bool flowRateChanged = (fabs(flowRate - lastLoggedFlowRate) > 0.1);          // Tolerance 0.1 L/min
        bool averageFlowChanged = (fabs(averageFlow - lastLoggedAverageFlow) > 0.1); // Tolerance 0.1 L/min

        // Only log if either flow rate or average flow has changed significantly
        if (flowRateChanged || averageFlowChanged || lastLoggedFlowRate == -1.0)
        {
            lastLogTime = millis();
            char msg[100];
            snprintf(msg, sizeof(msg), "Flow rate: %.2f L/min (Avg: %.2f/T: %.2f)", flowRate, averageFlow, threshold);
            serialPrintln(msg);
            logGPSDataFlow(flowRate);

            // Update last logged values
            lastLoggedFlowRate = flowRate;
            lastLoggedAverageFlow = averageFlow;
        }
    }
}

void logGPSDataFlow(float flow)
{
    if (!littleFSInitialized || !gps.location.isValid())
        return;

    // Additional check to prevent logging duplicate flow values
    static float lastFileLoggedFlow = -1.0;
    if (fabs(flow - lastFileLoggedFlow) < 0.05) // Very small tolerance for file logging
        return;

    DateTime now = rtc.now();

    String logFilename = getFlowLogFilename();
    File file = LittleFS.open(logFilename, "a");
    if (file)
    {
        file.printf("%02d/%02d/%04d,%02d:%02d:%02d,%.6f,%.6f,%.2f\n",
                    now.day(), now.month(), now.year(),
                    now.hour(), now.minute(), now.second(),
                    gps.location.lat(), gps.location.lng(), flow);
        file.close();

        // Update last logged flow value
        lastFileLoggedFlow = flow;
    }
}

void setup()
{
    Serial.begin(115200);
    delay(2000);
    serialPrintln("System starting...");

    // neo6m.begin(9600, SERIAL_8N1, RXD2, TXD2);
    // serialPrintln("GPS serial initialized");

    initGPS();

    initRTC();
    initLittleFS();

    pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseISR, FALLING);

    setupWiFi();
    server.on("/", handleRoot);
    server.on("/config", handleConfig);
    server.on("/datetime", handleDateTime);
    server.on("/serial", handleSerial);
    server.on("/pressure", handlePressure); // Add new endpoint
    server.on("/download", handleDownload);
    server.on("/delete", handleDelete);
    server.on("/timeTemp", handleTimeTemp);
    server.on("/download_gps_log", handleDownloadGPSLog);
    server.on("/delete_gps_log", handleDeleteGPSLog);
    server.on("/download_gps_track", handleDownloadGPSTrack);
    server.on("/delete_gps_track", handleDeleteGPSTrack);
    server.begin();
    serialPrintln("Web server started");

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW); // Initialize buzzer as off
}

// Add new handler for real-time pressure data
void handlePressure()
{
    String json;
    // Flow sensor handling
    if (flowRate == INFINITY)
    { // Handle potential invalid values
        server.send(500, "application/json", "{\"error\":\"Invalid flow reading\"}");
        return;
    }

    float averageFlow = calculateAverageFlow();
    float threshold = averageFlow * (1.0 + (currentConfig.flowThreshold / 100.0));

    json = "{";
    json += "\"current\":" + String(flowRate, 2) + ",";
    json += "\"average\":" + String(averageFlow, 2) + ",";
    json += "\"threshold\":" + String(threshold, 2);
    json += "}";
    server.send(200, "application/json", json);
}

// Updated handlers to use device-specific filenames
void handleDownloadGPSLog()
{
    String logFilename = getFlowLogFilename();
    if (LittleFS.exists(logFilename))
    {
        File file = LittleFS.open(logFilename, "r");
        if (file)
        {
            server.sendHeader("Content-Type", "text/csv");
            server.sendHeader("Content-Disposition", "attachment; filename=gps_log_" + String(currentConfig.deviceName) + ".csv");
            server.streamFile(file, "text/csv");
            file.close();
        }
        else
        {
            server.send(500, "text/plain", "Error reading GPS log");
        }
    }
    else
    {
        server.send(404, "text/plain", "GPS log not found");
    }
}

void handleDeleteGPSLog()
{
    String logFilename = getFlowLogFilename();
    if (LittleFS.remove(logFilename))
    {
        File file = LittleFS.open(logFilename, "w");
        if (file)
        {
            file.println("DateTime,Latitude,Longitude,Pressure");
            file.close();
            server.send(200, "text/plain", "GPS log reset successfully");
        }
        else
        {
            server.send(500, "text/plain", "Error creating new GPS log");
        }
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete GPS log");
    }
}

void handleDownloadGPSTrack()
{
    String trackFilename = getTrackLogFilename();
    if (LittleFS.exists(trackFilename))
    {
        File file = LittleFS.open(trackFilename, "r");
        if (file)
        {
            server.sendHeader("Content-Type", "text/csv");
            server.sendHeader("Content-Disposition", "attachment; filename=gps_track_" + String(currentConfig.deviceName) + ".csv");
            server.streamFile(file, "text/csv");
            file.close();
        }
        else
        {
            server.send(500, "text/plain", "Error reading track log");
        }
    }
    else
    {
        server.send(404, "text/plain", "Track log not found");
    }
}

void handleDeleteGPSTrack()
{
    String trackFilename = getTrackLogFilename();
    if (LittleFS.remove(trackFilename))
    {
        File file = LittleFS.open(trackFilename, "w");
        if (file)
        {
            file.println("Date,Time,Latitude,Longitude,Satellites");
            file.close();
            server.send(200, "text/plain", "Track log reset successfully");
        }
        else
        {
            server.send(500, "text/plain", "Error creating new track log");
        }
    }
    else
    {
        server.send(500, "text/plain", "Failed to delete track log");
    }
}

void handleTimeTemp()
{
    if (rtcInitialized)
    {
        DateTime now = rtc.now();
        String json = "{";
        json += "\"time\":\"" + String(now.timestamp(DateTime::TIMESTAMP_TIME)) + "\"";
        json += "}";

        server.send(200, "application/json", json);
    }
    else
    {
        server.send(500, "application/json", "{\"error\":\"RTC not initialized\"}");
    }
}

void loop()
{
    static unsigned long lastTrackLog = 0;
    if (millis() - lastTrackLog >= currentConfig.trackLogInterval * 1000)
    {
        logGPSTrackData();
        lastTrackLog = millis();
    }

    static unsigned long lastStatusUpdate = 0;
    const unsigned long STATUS_UPDATE_INTERVAL = 10000; // 10 seconds

    server.handleClient();
    processGPS();

    checkFlowAndLog();

    // Periodic status update
    unsigned long currentMillis = millis();
    if (currentMillis - lastStatusUpdate >= STATUS_UPDATE_INTERVAL)
    {
        lastStatusUpdate = currentMillis;

        if (gps.location.isValid())
        {
            // char gpsMsg[100];
            // snprintf(gpsMsg, sizeof(gpsMsg), "GPS - Lat: %.6f, Lng: %.6f, Satellites: %d",
            //          gps.location.lat(), gps.location.lng(), gps.satellites.value());
            // serialPrintln(gpsMsg);
        }
    }

    delay(100);
}