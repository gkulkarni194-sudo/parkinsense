#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>

using namespace std;

// Analysis Parameters
const float TREMOR_FREQ_MIN = 4.0;    // Hz - Parkinson's tremor range
const float TREMOR_FREQ_MAX = 6.0;    // Hz
const float ASYMMETRY_RATIO_LIMIT = 0.6;
const int HR_MIN = 50;                // BPM
const int HR_MAX = 120;               // BPM
const float GYRO_THRESHOLD = 3000.0;  // Tremor detection threshold

// Data structure to hold sensor readings
struct SensorData {
    unsigned long timestamp;
    int16_t accelX, accelY, accelZ;
    int16_t gyroX, gyroY, gyroZ;
    int heartRate;
    double latitude, longitude;
    int tremorDetected;
    float tremorFrequency;
};

// Read CSV file and parse data
vector<SensorData> readCSV(const string &filename) {
    ifstream file(filename);
    vector<SensorData> data;

    if (!file.is_open()) {
        cerr << "Error: Could not open file: " << filename << endl;
        return data;
    }

    string line;
    // Skip header line
    getline(file, line);

    cout << "Reading data from: " << filename << endl;

    while (getline(file, line)) {
        stringstream ss(line);
        string field;
        SensorData reading;

        try {
            // Parse CSV: Timestamp,AccelX,AccelY,AccelZ,GyroX,GyroY,GyroZ,HeartRate,Latitude,Longitude,TremorDetected,TremorFrequency
            getline(ss, field, ','); reading.timestamp = stoul(field);
            getline(ss, field, ','); reading.accelX = stoi(field);
            getline(ss, field, ','); reading.accelY = stoi(field);
            getline(ss, field, ','); reading.accelZ = stoi(field);
            getline(ss, field, ','); reading.gyroX = stoi(field);
            getline(ss, field, ','); reading.gyroY = stoi(field);
            getline(ss, field, ','); reading.gyroZ = stoi(field);
            getline(ss, field, ','); reading.heartRate = stoi(field);
            getline(ss, field, ','); reading.latitude = stod(field);
            getline(ss, field, ','); reading.longitude = stod(field);
            getline(ss, field, ','); reading.tremorDetected = stoi(field);
            getline(ss, field, ','); reading.tremorFrequency = stof(field);

            data.push_back(reading);
        } catch (const exception& e) {
            cerr << "Warning: Skipping malformed line" << endl;
            continue;
        }
    }

    file.close();
    cout << "Successfully loaded " << data.size() << " data points" << endl;
    return data;
}

// Calculate gyroscope magnitude for tremor analysis
float calculateGyroMagnitude(const SensorData &reading) {
    return sqrt(pow(reading.gyroX, 2) + pow(reading.gyroY, 2) + pow(reading.gyroZ, 2));
}

// Calculate accelerometer magnitude
float calculateAccelMagnitude(const SensorData &reading) {
    return sqrt(pow(reading.accelX, 2) + pow(reading.accelY, 2) + pow(reading.accelZ, 2));
}

// Analyze tremor data
void analyzeTremorData(const vector<SensorData> &data) {
    if (data.empty()) {
        cout << "\nNo data available for tremor analysis." << endl;
        return;
    }

    cout << "\n========================================" << endl;
    cout << "         TREMOR ANALYSIS REPORT         " << endl;
    cout << "========================================" << endl;

    int tremorCount = 0;
    int totalReadings = data.size();
    vector<float> tremorFrequencies;
    float maxGyroMag = 0.0;
    float avgGyroMag = 0.0;

    for (const auto &reading : data) {
        if (reading.tremorDetected == 1) {
            tremorCount++;
            if (reading.tremorFrequency >= TREMOR_FREQ_MIN &&
                reading.tremorFrequency <= TREMOR_FREQ_MAX) {
                tremorFrequencies.push_back(reading.tremorFrequency);
            }
        }

        float gyroMag = calculateGyroMagnitude(reading);
        avgGyroMag += gyroMag;
        if (gyroMag > maxGyroMag) {
            maxGyroMag = gyroMag;
        }
    }

    avgGyroMag /= totalReadings;

    cout << "\nTotal Readings: " << totalReadings << endl;
    cout << "Tremor Episodes Detected: " << tremorCount << endl;
    cout << "Tremor Percentage: " << fixed << setprecision(2)
         << (100.0 * tremorCount / totalReadings) << "%" << endl;

    if (!tremorFrequencies.empty()) {
        float avgFreq = 0.0;
        for (float freq : tremorFrequencies) {
            avgFreq += freq;
        }
        avgFreq /= tremorFrequencies.size();

        cout << "\nParkinson's Range Tremors (4-6 Hz): " << tremorFrequencies.size() << endl;
        cout << "Average Tremor Frequency: " << avgFreq << " Hz" << endl;
        cout << "Frequency Range: " << *min_element(tremorFrequencies.begin(), tremorFrequencies.end())
             << " - " << *max_element(tremorFrequencies.begin(), tremorFrequencies.end()) << " Hz" << endl;
    }

    cout << "\nGyroscope Statistics:" << endl;
    cout << "Average Magnitude: " << avgGyroMag << endl;
    cout << "Maximum Magnitude: " << maxGyroMag << endl;

    if (avgGyroMag > GYRO_THRESHOLD) {
        cout << "\n⚠️  WARNING: High tremor activity detected!" << endl;
    }

    // Severity assessment
    float severity = (float)tremorCount / totalReadings;
    cout << "\nSeverity Assessment: ";
    if (severity < 0.1) {
        cout << "MILD" << endl;
    } else if (severity < 0.3) {
        cout << "MODERATE" << endl;
    } else {
        cout << "SEVERE" << endl;
    }
}

// Analyze heart rate data
void analyzeHeartRate(const vector<SensorData> &data) {
    if (data.empty()) {
        cout << "\nNo data available for heart rate analysis." << endl;
        return;
    }

    cout << "\n========================================" << endl;
    cout << "       HEART RATE ANALYSIS REPORT       " << endl;
    cout << "========================================" << endl;

    vector<int> validHeartRates;
    int abnormalLow = 0;
    int abnormalHigh = 0;

    for (const auto &reading : data) {
        if (reading.heartRate > 0) {
            validHeartRates.push_back(reading.heartRate);

            if (reading.heartRate < HR_MIN) {
                abnormalLow++;
            } else if (reading.heartRate > HR_MAX) {
                abnormalHigh++;
            }
        }
    }

    if (validHeartRates.empty()) {
        cout << "\nNo valid heart rate data found." << endl;
        return;
    }

    // Calculate statistics
    float avgHR = 0.0;
    for (int hr : validHeartRates) {
        avgHR += hr;
    }
    avgHR /= validHeartRates.size();

    int minHR = *min_element(validHeartRates.begin(), validHeartRates.end());
    int maxHR = *max_element(validHeartRates.begin(), validHeartRates.end());

    cout << "\nValid Heart Rate Readings: " << validHeartRates.size() << endl;
    cout << "Average Heart Rate: " << fixed << setprecision(1) << avgHR << " BPM" << endl;
    cout << "Minimum Heart Rate: " << minHR << " BPM" << endl;
    cout << "Maximum Heart Rate: " << maxHR << " BPM" << endl;

    cout << "\nAbnormal Readings:" << endl;
    cout << "Below Normal (<" << HR_MIN << " BPM): " << abnormalLow
         << " (" << (100.0 * abnormalLow / validHeartRates.size()) << "%)" << endl;
    cout << "Above Normal (>" << HR_MAX << " BPM): " << abnormalHigh
         << " (" << (100.0 * abnormalHigh / validHeartRates.size()) << "%)" << endl;

    if (abnormalLow > 0 || abnormalHigh > 0) {
        cout << "\n⚠️  WARNING: Abnormal heart rate episodes detected!" << endl;
    } else {
        cout << "\n✓ All heart rate readings are within normal range." << endl;
    }
}

// Analyze movement symmetry (for arm swing asymmetry)
void analyzeMovementSymmetry(const vector<SensorData> &data) {
    if (data.empty()) {
        cout << "\nNo data available for movement analysis." << endl;
        return;
    }

    cout << "\n========================================" << endl;
    cout << "      MOVEMENT SYMMETRY ANALYSIS        " << endl;
    cout << "========================================" << endl;

    // Analyze X, Y, Z axis separately
    vector<float> accelX, accelY, accelZ;
    vector<float> gyroX, gyroY, gyroZ;

    for (const auto &reading : data) {
        accelX.push_back(abs(reading.accelX));
        accelY.push_back(abs(reading.accelY));
        accelZ.push_back(abs(reading.accelZ));
        gyroX.push_back(abs(reading.gyroX));
        gyroY.push_back(abs(reading.gyroY));
        gyroZ.push_back(abs(reading.gyroZ));
    }

    // Calculate swing/movement range for each axis
    float swingAccelX = *max_element(accelX.begin(), accelX.end()) - *min_element(accelX.begin(), accelX.end());
    float swingAccelY = *max_element(accelY.begin(), accelY.end()) - *min_element(accelY.begin(), accelY.end());
    float swingAccelZ = *max_element(accelZ.begin(), accelZ.end()) - *min_element(accelZ.begin(), accelZ.end());

    float swingGyroX = *max_element(gyroX.begin(), gyroX.end()) - *min_element(gyroX.begin(), gyroX.end());
    float swingGyroY = *max_element(gyroY.begin(), gyroY.end()) - *min_element(gyroY.begin(), gyroY.end());
    float swingGyroZ = *max_element(gyroZ.begin(), gyroZ.end()) - *min_element(gyroZ.begin(), gyroZ.end());

    cout << "\nAccelerometer Movement Range:" << endl;
    cout << "X-axis: " << swingAccelX << endl;
    cout << "Y-axis: " << swingAccelY << endl;
    cout << "Z-axis: " << swingAccelZ << endl;

    cout << "\nGyroscope Movement Range:" << endl;
    cout << "X-axis: " << swingGyroX << endl;
    cout << "Y-axis: " << swingGyroY << endl;
    cout << "Z-axis: " << swingGyroZ << endl;

    // Detect dominant movement axis
    float maxAccel = max({swingAccelX, swingAccelY, swingAccelZ});
    float maxGyro = max({swingGyroX, swingGyroY, swingGyroZ});

    cout << "\nDominant Movement Axis: ";
    if (maxAccel == swingAccelX) cout << "X (forward/backward)" << endl;
    else if (maxAccel == swingAccelY) cout << "Y (left/right)" << endl;
    else cout << "Z (up/down)" << endl;

    // Check for reduced movement (bradykinesia indicator)
    float totalMovement = swingAccelX + swingAccelY + swingAccelZ;
    cout << "\nTotal Movement Score: " << totalMovement << endl;

    if (totalMovement < 10000) {
        cout << "⚠️  Reduced movement detected (possible bradykinesia)" << endl;
    }
}

// Analyze GPS data and patient mobility
void analyzeLocation(const vector<SensorData> &data) {
    if (data.empty()) {
        cout << "\nNo data available for location analysis." << endl;
        return;
    }

    cout << "\n========================================" << endl;
    cout << "        LOCATION & MOBILITY REPORT      " << endl;
    cout << "========================================" << endl;

    // Check if GPS data is available
    bool hasGPS = false;
    double firstLat = 0, firstLon = 0;
    double maxDistance = 0.0;

    for (size_t i = 0; i < data.size(); i++) {
        if (data[i].latitude != 0.0 || data[i].longitude != 0.0) {
            if (!hasGPS) {
                hasGPS = true;
                firstLat = data[i].latitude;
                firstLon = data[i].longitude;
                cout << "\nInitial Location: " << fixed << setprecision(6)
                     << firstLat << ", " << firstLon << endl;
            }

            // Calculate approximate distance from start (Haversine would be more accurate)
            double latDiff = abs(data[i].latitude - firstLat);
            double lonDiff = abs(data[i].longitude - firstLon);
            double distance = sqrt(latDiff*latDiff + lonDiff*lonDiff) * 111000; // rough meters

            if (distance > maxDistance) {
                maxDistance = distance;
            }
        }
    }

    if (hasGPS) {
        cout << "Maximum Distance Traveled: " << fixed << setprecision(1)
             << maxDistance << " meters (approximate)" << endl;

        if (maxDistance < 10) {
            cout << "Patient remained mostly stationary." << endl;
        } else if (maxDistance < 100) {
            cout << "Limited mobility detected." << endl;
        } else {
            cout << "Good mobility range detected." << endl;
        }
    } else {
        cout << "\nNo GPS data available in this recording." << endl;
    }
}

// Generate comprehensive summary report
void generateSummaryReport(const vector<SensorData> &data) {
    cout << "\n\n========================================" << endl;
    cout << "           SUMMARY REPORT               " << endl;
    cout << "========================================" << endl;

    if (data.empty()) {
        cout << "\nNo data to analyze!" << endl;
        return;
    }

    cout << "\nRecording Duration: " << (data.back().timestamp - data.front().timestamp) / 1000.0
         << " seconds" << endl;
    cout << "Total Data Points: " << data.size() << endl;

    // Count significant events
    int tremorEvents = 0;
    int hrAbnormal = 0;

    for (const auto &reading : data) {
        if (reading.tremorDetected == 1) tremorEvents++;
        if (reading.heartRate > 0 && (reading.heartRate < HR_MIN || reading.heartRate > HR_MAX)) {
            hrAbnormal++;
        }
    }

    cout << "\nKey Findings:" << endl;
    cout << "• Tremor Events: " << tremorEvents << endl;
    cout << "• Heart Rate Abnormalities: " << hrAbnormal << endl;

    cout << "\n========================================" << endl;
}

int main() {
    cout << "========================================" << endl;
    cout << "  Parkinson's Tremor Data Analyzer     " << endl;
    cout << "========================================\n" << endl;

    // Get filename from user
    string filename;
    cout << "Enter CSV filename (or full path): ";
    getline(cin, filename);

    // Trim whitespace
    filename.erase(0, filename.find_first_not_of(" \t\n\r"));
    filename.erase(filename.find_last_not_of(" \t\n\r") + 1);

    // Load data
    vector<SensorData> data = readCSV(filename);

    if (data.empty()) {
        cerr << "\nFailed to load data. Please check the file path and format." << endl;
        cout << "\nPress Enter to exit...";
        cin.get();
        return 1;
    }

    // Perform all analyses
    analyzeTremorData(data);
    analyzeHeartRate(data);
    analyzeMovementSymmetry(data);
    analyzeLocation(data);
    generateSummaryReport(data);

    cout << "\n\nAnalysis complete!" << endl;
    cout << "Press Enter to exit...";
    cin.get();

    return 0;
}

/*
==============================================
HOW TO USE THIS ANALYZER:
==============================================

1. COMPILE:
   g++ csv_analyzer.cpp -o csv_analyzer.exe -static

2. RUN:
   csv_analyzer.exe

3. ENTER CSV FILENAME:
   - Full path: C:\Users\dell\Downloads\tremor_data_20241205_143052.csv
   - Or just filename if in same folder: tremor_data.csv

4. VIEW RESULTS:
   The program will generate comprehensive reports including:
   - Tremor frequency analysis
   - Heart rate monitoring
   - Movement symmetry assessment
   - GPS location tracking
   - Summary statistics

==============================================
CSV FORMAT EXPECTED:
==============================================

Timestamp,AccelX,AccelY,AccelZ,GyroX,GyroY,GyroZ,HeartRate,Latitude,Longitude,TremorDetected,TremorFrequency
1234,250,-130,16384,45,-23,12,72,18.520430,73.856743,0,2.34
...

This matches the output from the Arduino data logger.

==============================================
*/
