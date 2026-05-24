#include <iostream>
#include <fstream>
#include <string>
#include <ctime>
#include <sstream>
#include <chrono>
#include <thread>
#include <csignal>
#include <vector>
#include <cstdio>

#ifdef _WIN32
    #include <windows.h>
#else
    #include <fcntl.h>
    #include <termios.h>
    #include <unistd.h>
#endif

using namespace std;

// Global flag for graceful exit
volatile bool keepRunning = true;

// Signal handler for Ctrl+C
void signalHandler(int signum) {
    cout << "\n\n*** Ctrl+C detected! Stopping and saving data... ***" << endl;
    keepRunning = false;
}

class SerialPort {
private:
#ifdef _WIN32
    HANDLE hSerial;
#else
    int fd;
#endif

public:
    SerialPort(const string& portName, int baudRate) {
#ifdef _WIN32
        string fullPortName = "\\\\.\\" + portName;

        hSerial = CreateFileA(fullPortName.c_str(),
                           GENERIC_READ | GENERIC_WRITE,
                           0,
                           NULL,
                           OPEN_EXISTING,
                           FILE_ATTRIBUTE_NORMAL,
                           NULL);

        if (hSerial == INVALID_HANDLE_VALUE) {
            throw runtime_error("Error opening serial port");
        }

        DCB dcbSerialParams = {0};
        dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

        if (!GetCommState(hSerial, &dcbSerialParams)) {
            CloseHandle(hSerial);
            throw runtime_error("Error getting serial port state");
        }

        dcbSerialParams.BaudRate = baudRate;
        dcbSerialParams.ByteSize = 8;
        dcbSerialParams.StopBits = ONESTOPBIT;
        dcbSerialParams.Parity = NOPARITY;
        dcbSerialParams.fDtrControl = DTR_CONTROL_ENABLE;
        dcbSerialParams.fRtsControl = RTS_CONTROL_ENABLE;

        if (!SetCommState(hSerial, &dcbSerialParams)) {
            CloseHandle(hSerial);
            throw runtime_error("Error setting serial port state");
        }

        COMMTIMEOUTS timeouts = {0};
        timeouts.ReadIntervalTimeout = 100;
        timeouts.ReadTotalTimeoutConstant = 100;
        timeouts.ReadTotalTimeoutMultiplier = 10;

        if (!SetCommTimeouts(hSerial, &timeouts)) {
            CloseHandle(hSerial);
            throw runtime_error("Error setting timeouts");
        }

        PurgeComm(hSerial, PURGE_RXCLEAR | PURGE_TXCLEAR);
        Sleep(2000);

#else
        fd = open(portName.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
        if (fd < 0) {
            throw runtime_error("Error opening serial port");
        }

        struct termios tty;
        if (tcgetattr(fd, &tty) != 0) {
            close(fd);
            throw runtime_error("Error getting serial attributes");
        }

        speed_t speed;
        switch(baudRate) {
            case 9600: speed = B9600; break;
            case 19200: speed = B19200; break;
            case 38400: speed = B38400; break;
            case 57600: speed = B57600; break;
            case 115200: speed = B115200; break;
            default: speed = B9600; break;
        }

        cfsetospeed(&tty, speed);
        cfsetispeed(&tty, speed);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_iflag &= ~IGNBRK;
        tty.c_lflag = 0;
        tty.c_oflag = 0;
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 10;

        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;

        if (tcsetattr(fd, TCSANOW, &tty) != 0) {
            close(fd);
            throw runtime_error("Error setting serial attributes");
        }

        tcflush(fd, TCIOFLUSH);
        sleep(2);
#endif
    }

    ~SerialPort() {
#ifdef _WIN32
        if (hSerial != INVALID_HANDLE_VALUE) {
            CloseHandle(hSerial);
        }
#else
        if (fd >= 0) {
            close(fd);
        }
#endif
    }

    string readLine() {
        string line;
        char c;
        int timeoutCount = 0;

#ifdef _WIN32
        DWORD bytesRead;
        while (keepRunning) {
            if (ReadFile(hSerial, &c, 1, &bytesRead, NULL) && bytesRead > 0) {
                if (c == '\n') {
                    return line;
                }
                if (c != '\r') {
                    line += c;
                }
                timeoutCount = 0;
            } else {
                timeoutCount++;
                if (timeoutCount > 100) {
                    return line;
                }
                Sleep(10);
            }

            if (line.length() > 1000) {
                return line;
            }
        }
#else
        int n;
        while (keepRunning) {
            n = read(fd, &c, 1);
            if (n > 0) {
                if (c == '\n') {
                    return line;
                }
                if (c != '\r') {
                    line += c;
                }
                timeoutCount = 0;
            } else {
                timeoutCount++;
                if (timeoutCount > 100) {
                    return line;
                }
                usleep(10000);
            }

            if (line.length() > 1000) {
                return line;
            }
        }
#endif
        return line;
    }

    bool isOpen() {
#ifdef _WIN32
        return hSerial != INVALID_HANDLE_VALUE;
#else
        return fd >= 0;
#endif
    }
};

vector<string> split(const string& s, char delimiter) {
    vector<string> tokens;
    string token;
    istringstream tokenStream(s);
    while (getline(tokenStream, token, delimiter)) {
        tokens.push_back(token);
    }
    return tokens;
}

string trim(const string& str) {
    size_t first = str.find_first_not_of(" \t\n\r");
    if (first == string::npos) return "";
    size_t last = str.find_last_not_of(" \t\n\r");
    return str.substr(first, (last - first + 1));
}

class CSVLogger {
private:
    FILE* csvFile;  // Using C-style FILE* for more reliable writing
    string filename;
    int lineCount;
    int writeAttempts;
    int writeFailures;

public:
    CSVLogger() : csvFile(NULL), lineCount(0), writeAttempts(0), writeFailures(0) {
        // Generate filename with timestamp
        time_t now = time(0);
        tm* ltm = localtime(&now);

        char buffer[100];
        sprintf(buffer, "sensor_data_%04d%02d%02d_%02d%02d%02d.csv",
                1900 + ltm->tm_year, 1 + ltm->tm_mon, ltm->tm_mday,
                ltm->tm_hour, ltm->tm_min, ltm->tm_sec);

        filename = string(buffer);

        // Open file using C-style for maximum reliability
        csvFile = fopen(filename.c_str(), "w");

        if (csvFile == NULL) {
            throw runtime_error("CRITICAL: Could not create CSV file!");
        }

        cout << "\n=== CSV FILE DIAGNOSTICS ===" << endl;
        cout << "File created: " << filename << endl;
        cout << "File pointer: " << (csvFile != NULL ? "Valid" : "NULL") << endl;

        // Write header immediately
        const char* header = "Timestamp,Accel_X,Accel_Y,Accel_Z,Gyro_X,Gyro_Y,Gyro_Z,Temp_C,BPM,AvgBPM,Latitude,Longitude,GPS_Status\n";

        size_t written = fwrite(header, 1, strlen(header), csvFile);
        fflush(csvFile);  // Force immediate write

        cout << "Header length: " << strlen(header) << " bytes" << endl;
        cout << "Bytes written: " << written << " bytes" << endl;
        cout << "Header written: " << (written == strlen(header) ? "SUCCESS" : "FAILED") << endl;
        cout << "=========================\n" << endl;

        if (written != strlen(header)) {
            fclose(csvFile);
            throw runtime_error("Failed to write CSV header!");
        }
    }

    ~CSVLogger() {
        if (csvFile != NULL) {
            fflush(csvFile);
            fclose(csvFile);
            cout << "\n=== FINAL STATISTICS ===" << endl;
            cout << "Total lines logged: " << lineCount << endl;
            cout << "Write attempts: " << writeAttempts << endl;
            cout << "Write failures: " << writeFailures << endl;
            cout << "Data saved to: " << filename << endl;
            cout << "=======================" << endl;
        }
    }

    void writeLine(const string& line) {
        if (csvFile == NULL) {
            cerr << "ERROR: CSV file is NULL!" << endl;
            return;
        }

        if (line.empty() || line.find("DATA,") != 0) {
            return;
        }

        writeAttempts++;

        try {
            // Get timestamp
            time_t now = time(0);
            tm* ltm = localtime(&now);

            char timestamp[50];
            sprintf(timestamp, "%04d-%02d-%02d %02d:%02d:%02d",
                    1900 + ltm->tm_year, 1 + ltm->tm_mon, ltm->tm_mday,
                    ltm->tm_hour, ltm->tm_min, ltm->tm_sec);

            // Split and parse data
            vector<string> parts = split(line, ',');

            // Trim all parts
            for (size_t i = 0; i < parts.size(); i++) {
                parts[i] = trim(parts[i]);
            }

            // Show first 3 lines for debugging
            if (lineCount < 3) {
                cout << "\n[DEBUG LINE " << lineCount + 1 << "]" << endl;
                cout << "Raw: " << line << endl;
                cout << "Parts: " << parts.size() << endl;
                for (size_t i = 0; i < parts.size() && i < 15; i++) {
                    cout << "  [" << i << "] = '" << parts[i] << "'" << endl;
                }
            }

            // Expected: DATA, MPU, ax, ay, az, gx, gy, gz, temp, HR, bpm, avgBpm, GPS, lat, lon
            // Index:      0    1    2   3   4   5   6   7    8     9   10   11      12   13   14

            if (parts.size() >= 15) {
                string gpsStatus = "OK";

                // Check GPS validity
                if (parts[13].find("NO_FIX") != string::npos ||
                    parts[14].find("NO_FIX") != string::npos ||
                    parts[13] == "0.000000" || parts[13] == "0.0" || parts[13] == "0") {
                    gpsStatus = "NO_FIX";
                    parts[13] = "0.0";
                    parts[14] = "0.0";
                }

                // Build CSV line
                char csvLine[500];
                sprintf(csvLine, "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n",
                        timestamp,
                        parts[2].c_str(), parts[3].c_str(), parts[4].c_str(),  // accel
                        parts[5].c_str(), parts[6].c_str(), parts[7].c_str(),  // gyro
                        parts[8].c_str(),                                       // temp
                        parts[10].c_str(), parts[11].c_str(),                  // bpm, avgBpm
                        parts[13].c_str(), parts[14].c_str(),                  // lat, lon
                        gpsStatus.c_str());

                // Write to file
                size_t len = strlen(csvLine);
                size_t written = fwrite(csvLine, 1, len, csvFile);
                fflush(csvFile);  // CRITICAL: Force write to disk

                if (written == len) {
                    lineCount++;
                    cout << "[" << lineCount << "] SAVED: "
                         << "A:" << parts[2] << "," << parts[3] << "," << parts[4]
                         << " | HR:" << parts[11]
                         << " | GPS:" << (gpsStatus == "OK" ? "Fix" : "No Fix")
                         << endl;
                } else {
                    writeFailures++;
                    cerr << "[ERROR] Write failed! Expected " << len << " bytes, wrote " << written << endl;
                }

            } else {
                writeFailures++;
                cout << "[WARN] Incomplete data (" << parts.size() << " parts)" << endl;
            }

        } catch (const exception& e) {
            writeFailures++;
            cerr << "[ERROR] Exception: " << e.what() << endl;
        }
    }

    string getFilename() const { return filename; }
    int getLineCount() const { return lineCount; }
    int getWriteAttempts() const { return writeAttempts; }
    int getWriteFailures() const { return writeFailures; }
};

int main() {
    cout << "\n========================================" << endl;
    cout << "  Multi-Sensor Data Logger v2.3 (DEBUG)" << endl;
    cout << "========================================\n" << endl;

    string portName;
    cout << "Enter COM port (e.g., COM3): ";
    getline(cin, portName);
    portName = trim(portName);

    if (portName.empty()) {
        cerr << "Error: No COM port specified!" << endl;
        cout << "\nPress Enter to exit...";
        cin.get();
        return 1;
    }

    cout << "\n*** Close Arduino IDE Serial Monitor! ***\n" << endl;
    cout << "Press Enter to continue...";
    cin.get();

    signal(SIGINT, signalHandler);

    try {
        cout << "\nOpening " << portName << " at 115200 baud..." << endl;
        SerialPort serial(portName, 115200);

        if (!serial.isOpen()) {
            cerr << "Failed to open serial port!" << endl;
            return 1;
        }

        cout << "Serial port opened successfully!" << endl;
        cout << "Waiting for Arduino to initialize...\n" << endl;

        this_thread::sleep_for(chrono::seconds(2));

        // Create CSV logger
        CSVLogger logger;

        cout << "\n*** LOGGING STARTED - Press Ctrl+C to stop ***\n" << endl;

        int totalLines = 0;
        int dataLines = 0;

        while (keepRunning) {
            string line = serial.readLine();
            totalLines++;

            if (!line.empty()) {
                if (line.find("DATA,") == 0) {
                    dataLines++;
                    logger.writeLine(line);

                    // Show stats every 20 data lines
                    if (dataLines % 20 == 0) {
                        cout << "\n--- Status: " << dataLines << " data lines processed ---" << endl;
                    }
                } else {
                    cout << "[Arduino]: " << line << endl;
                }
            }

            // Warning if no data
            if (totalLines > 100 && dataLines == 0) {
                cout << "\nWARNING: Read " << totalLines << " lines but no DATA lines found!" << endl;
                cout << "Check if Arduino is sending data in format: DATA,MPU,..." << endl;
                totalLines = 0;  // Reset to avoid spam
            }
        }

        cout << "\n\n*** LOGGING STOPPED ***" << endl;
        cout << "Check the file: " << logger.getFilename() << endl;
        cout << "\nPress Enter to exit...";
        cin.ignore();
        cin.get();

    } catch (const exception& e) {
        cerr << "\nERROR: " << e.what() << endl;
        cout << "\nPress Enter to exit...";
        cin.get();
        return 1;
    }

    return 0;
}

/*
COMPILATION:
  Windows: g++ -o sensor_logger.exe sensor_logger.cpp -static -std=c++11
  Linux:   g++ -o sensor_logger sensor_logger.cpp -std=c++11

TROUBLESHOOTING:
1. If CSV is created but empty:
   - Check Arduino is sending lines starting with "DATA,"
   - Verify Arduino Serial.println() is working

2. If CSV is not created at all:
   - Check file permissions in current directory
   - Try running as administrator

3. To manually test CSV writing:
   - Open the CSV file immediately after running
   - If it exists but is empty, file writing is the issue
   - If it doesn't exist, file creation is the issue
*/
