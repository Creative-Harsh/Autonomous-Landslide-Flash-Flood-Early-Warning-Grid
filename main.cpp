#include <iostream>
#include <vector>
#include <map>
#include <string>
#include <fstream>
#include <algorithm>
// #include <functional>
#include <iomanip>
#include <stdexcept>
#include <cstring>
#include <limits>

using namespace std;

namespace DisasterCore {
namespace Sensors {

inline double clampValue(double value, double low, double high) {
    return max(low, min(value, high));
}

inline double computeHazardIndex(double rainfall, double slopeAngle) {
    return clampValue((rainfall * 0.55) + (slopeAngle * 0.45), 0.0, 100.0);
}

inline double computeHazardIndex(double soilSaturation, double vibrationFrequency, bool) {
    return clampValue((soilSaturation * 0.65) + (vibrationFrequency * 0.35), 0.0, 100.0);
}

class TelemetryAuditor;

class TelemetryBuffer {
    double* readings;
    size_t capacity;
    size_t count;
public:
    explicit TelemetryBuffer(size_t size = 4) : readings(new double[size]), capacity(size), count(0) {
        fill(readings, readings + capacity, 0.0);
    }
    TelemetryBuffer(const TelemetryBuffer& other) : readings(new double[other.capacity]), capacity(other.capacity), count(other.count) {
        copy(other.readings, other.readings + capacity, readings);
    }
    TelemetryBuffer& operator=(const TelemetryBuffer& other) {
        if (this != &other) {
            double* temp = new double[other.capacity];
            copy(other.readings, other.readings + other.capacity, temp);
            delete[] readings;
            readings = temp;
            capacity = other.capacity;
            count = other.count;
        }
        return *this;
    }
    ~TelemetryBuffer() { delete[] readings; }
    void add(double value) {
        if (count == capacity) {
            size_t newCapacity = capacity * 2;
            double* temp = new double[newCapacity];
            copy(readings, readings + count, temp);
            delete[] readings;
            readings = temp;
            capacity = newCapacity;
        }
        readings[count++] = value;
    }
    double average() const {
        if (count == 0) return 0.0;
        double total = 0;
        for (size_t i = 0; i < count; ++i) total += readings[i];
        return total / count;
    }
    size_t getCount() const { return count; }
};

class DisasterTelemetryDevice {
protected:
    string deviceCode;
public:
    explicit DisasterTelemetryDevice(const string& code = "DEV-00") : deviceCode(code) {}
    virtual ~DisasterTelemetryDevice() {}
    string getDeviceCode() const { return deviceCode; }
};

class SolarPoweredNode : virtual public DisasterTelemetryDevice {
protected:
    int batteryLevel;
public:
    SolarPoweredNode() : batteryLevel(100) {}
    void useBattery(int amount) { batteryLevel = max(0, batteryLevel - amount); }
    int getBatteryLevel() const { return batteryLevel; }
};

class WirelessLoRaTransceiver : virtual public DisasterTelemetryDevice {
protected:
    bool connected;
public:
    WirelessLoRaTransceiver() : connected(true) {}
    void setConnection(bool status) { connected = status; }
    bool isConnected() const { return connected; }
};

class PowerSubsystem {
    int backupHours;
public:
    explicit PowerSubsystem(int hours = 12) : backupHours(hours) {}
    int getBackupHours() const { return backupHours; }
};

class BaseSensorNode : public SolarPoweredNode, public WirelessLoRaTransceiver {
protected:
    string stationName;
    double lastHazard;
    PowerSubsystem power;
public:
    BaseSensorNode(const string& code, const string& name) : DisasterTelemetryDevice(code), stationName(name), lastHazard(0), power(12) {}
    virtual void readTelemetry() = 0;
    virtual double evaluateThreshold() = 0;
    virtual ~BaseSensorNode() {}
    string getStationName() const { return stationName; }
    double getLastHazard() const { return lastHazard; }
};

class AutonomousHybridProbe : public BaseSensorNode {
    double rainfall;
    double slopeAngle;
    double soilSaturation;
    double vibrationFrequency;
    TelemetryBuffer history;
public:
    AutonomousHybridProbe(const string& code, const string& name, double rain, double slope, double soil, double vibration)
        : BaseSensorNode(code, name), rainfall(rain), slopeAngle(slope), soilSaturation(soil), vibrationFrequency(vibration), history(4) {}
    void readTelemetry() override {
        if (!isConnected()) throw runtime_error("Probe is not connected to the LoRa network.");
        if (rainfall < 0 || slopeAngle < 0 || soilSaturation < 0 || vibrationFrequency < 0)
            throw invalid_argument("Sensor readings cannot be negative.");
        history.add(computeHazardIndex(rainfall, slopeAngle));
        history.add(computeHazardIndex(soilSaturation, vibrationFrequency, true));
        useBattery(2);
    }
    double evaluateThreshold() override {
        double rainSlope = computeHazardIndex(rainfall, slopeAngle);
        double soilVibration = computeHazardIndex(soilSaturation, vibrationFrequency, true);
        lastHazard = max(rainSlope, soilVibration);
        return lastHazard;
    }
    friend class TelemetryAuditor;
};

class TelemetryAuditor {
public:
    static void inspect(const AutonomousHybridProbe& probe) {
        cout << "[AUDIT] Raw readings for " << probe.stationName << ": rainfall=" << probe.rainfall
             << ", slope=" << probe.slopeAngle << ", soil=" << probe.soilSaturation
             << ", vibration=" << probe.vibrationFrequency << '\n';
    }
};

class SensorStation {
    string stationId;
    string location;
    double hazard;
    vector<string> sensorCodes;
    static int activeStations;
public:
    SensorStation(const string& id = "ST-00", const string& place = "Unknown") : stationId(id), location(place), hazard(0) { ++activeStations; }
    SensorStation(const SensorStation& other) : stationId(other.stationId), location(other.location), hazard(other.hazard), sensorCodes(other.sensorCodes) { ++activeStations; }
    ~SensorStation() { --activeStations; }
    void addSensor(const string& code) { sensorCodes.push_back(code); }
    void updateHazard(double value) { hazard = clampValue(value, 0, 100); }
    double getHazard() const { return hazard; }
    string getId() const { return stationId; }
    static int getActiveStations() { return activeStations; }
    SensorStation& operator+=(const SensorStation& other) {
        sensorCodes.insert(sensorCodes.end(), other.sensorCodes.begin(), other.sensorCodes.end());
        hazard = max(hazard, other.hazard);
        return *this;
    }
    friend SensorStation operator+(SensorStation left, const SensorStation& right) {
        left += right;
        return left;
    }
    friend bool operator>(const SensorStation& a, const SensorStation& b) { return a.hazard > b.hazard; }
    friend ostream& operator<<(ostream& out, const SensorStation& station) {
        out << left << setw(12) << station.stationId << setw(20) << station.location << setw(12) << station.hazard << station.sensorCodes.size();
        return out;
    }
    friend istream& operator>>(istream& in, SensorStation& station) {
        cout << "Enter station ID and location (use _ instead of spaces): ";
        in >> station.stationId >> station.location;
        return in;
    }
};
int SensorStation::activeStations = 0;

class EarlyWarningSiren {
    string region;
    string level;
    static int globalAlertLevel;
public:
    explicit EarlyWarningSiren(const string& area = "Unassigned") : region(area), level("LOW") {}
    void trigger(double hazard) {
        if (hazard >= 75) level = "CRITICAL";
        else if (hazard >= 55) level = "HIGH";
        else if (hazard >= 30) level = "MODERATE";
        else level = "LOW";
        globalAlertLevel = max(globalAlertLevel, (hazard >= 75 ? 4 : hazard >= 55 ? 3 : hazard >= 30 ? 2 : 1));
        if (hazard >= 30) cout << "\n!!! " << level << " ALERT for " << region << " - Siren activated !!!\n";
        else cout << "No siren required for " << region << ". Risk is " << level << ".\n";
    }
    static int getGlobalAlertLevel() { return globalAlertLevel; }
};
int EarlyWarningSiren::globalAlertLevel = 1;

} // namespace Sensors

namespace Alerts {

struct IncidentRecord {
    char stationId[24];
    char region[40];
    double hazard;
    int alertLevel;
};

class SensorFailureException : public exception {
    string message;
public:
    explicit SensorFailureException(const string& msg) : message(msg) {}
    const char* what() const noexcept override { return message.c_str(); }
};
class TelemetryChecksumMismatch : public exception {
    string message;
public:
    explicit TelemetryChecksumMismatch(const string& msg) : message(msg) {}
    const char* what() const noexcept override { return message.c_str(); }
};
class ThresholdOverflowException : public exception {
    string message;
public:
    explicit ThresholdOverflowException(const string& msg) : message(msg) {}
    const char* what() const noexcept override { return message.c_str(); }
};

class IncidentLogger {
    string fileName;
public:
    explicit IncidentLogger(const string& file = "incidents.dat") : fileName(file) {}
    bool save(const IncidentRecord& record) const {
        fstream file(fileName, ios::binary | ios::in | ios::out);
        if (!file) {
            ofstream create(fileName, ios::binary);
            create.close();
            file.open(fileName, ios::binary | ios::in | ios::out);
        }
        if (!file) return false;
        file.seekp(0, ios::end);
        streampos oldPosition = file.tellp();
        file.write(reinterpret_cast<const char*>(&record), sizeof(record));
        if (!file) {
            file.clear();
            file.seekp(oldPosition);
            file.flush();
            file.close();
            ofstream rollback(fileName, ios::binary | ios::in | ios::out);
            rollback.seekp(oldPosition);
            rollback.close();
            return false;
        }
        file.flush();
        file.seekg(oldPosition);
        IncidentRecord check{};
        file.read(reinterpret_cast<char*>(&check), sizeof(check));
        bool valid = file.good() && memcmp(&check, &record, sizeof(record)) == 0;
        file.close();
        if (!valid) {
            fstream rollback(fileName, ios::binary | ios::in | ios::out);
            rollback.seekp(oldPosition);
            rollback.close();
        }
        return valid;
    }
    void showAll() const {
        ifstream file(fileName, ios::binary);
        if (!file) { cout << "No incident history found yet.\n"; return; }
        IncidentRecord record{};
        cout << "\n--- SAVED INCIDENT HISTORY ---\n";
        cout << left << setw(14) << "Station" << setw(20) << "Region" << setw(12) << "Hazard" << "Level\n";
        while (file.read(reinterpret_cast<char*>(&record), sizeof(record)))
            cout << left << setw(14) << record.stationId << setw(20) << record.region << setw(12) << fixed << setprecision(1) << record.hazard << record.alertLevel << '\n';
    }
};

struct HazardPriority {
    bool operator()(const Sensors::SensorStation& a, const Sensors::SensorStation& b) const { return a > b; }
};

ostream& tableHeader(ostream& out) {
    out << left << setw(12) << "STATION" << setw(20) << "REGION" << setw(12) << "RISK" << "SENSORS\n";
    out << string(52, '-') << '\n';
    return out;
}

} // namespace Alerts
} // namespace DisasterCore

using namespace DisasterCore::Sensors;
using namespace DisasterCore::Alerts;

// Updates the value through a reference and returns the same object by reference.
double& accumulateTelemetry(double& total, double newReading) {
    total += newReading;
    return total;
}

class EvacuationRoute {
public:
    bool operator()(const SensorStation& station) const { return station.getHazard() >= 55; }
};

void showMenu() {
    cout << "\n========== ALF-EWG MONITORING SYSTEM =========="
         << "\n1. Add monitoring station"
         << "\n2. Run sensor sweep"
         << "\n3. Display station risk report"
         << "\n4. Show saved incident history"
         << "\n5. Inspect raw sensor readings (auditor)"
         << "\n6. Show network statistics"
         << "\n0. Exit"
         << "\nChoose an option: ";
}

int main() {
    vector<SensorStation> stations;
    vector<BaseSensorNode*> nodes;
    map<string, double> regionalRisk;
    vector<AutonomousHybridProbe*> probes;
    IncidentLogger logger;

    // A few sample stations make the first run easy to demonstrate.
    stations.emplace_back("ST-101", "Uttarkashi");
    stations.emplace_back("ST-102", "Rudraprayag");
    stations[0].addSensor("P-101");
    stations[1].addSensor("P-102");
    probes.push_back(new AutonomousHybridProbe("P-101", "Uttarkashi Probe", 68, 72, 80, 65));
    probes.push_back(new AutonomousHybridProbe("P-102", "Rudraprayag Probe", 32, 40, 45, 30));
    for (auto* probe : probes) nodes.push_back(probe);

    double accumulatedRisk = 0;
    int choice;
    do {
        showMenu();
        if (!(cin >> choice)) {
            cin.clear();
            cin.ignore(numeric_limits<streamsize>::max(), '\n');
            cout << "Please enter a valid menu number.\n";
            continue;
        }
        try {
            if (choice == 1) {
                string id, region;
                double rain, slope, soil, vibration;
                cout << "Enter station ID and region (use _ instead of spaces): ";
                cin >> id >> region;
                cout << "Enter rainfall, slope angle, soil saturation and vibration (0-100): ";
                cin >> rain >> slope >> soil >> vibration;
                if (!cin) throw SensorFailureException("Invalid sensor input.");
                if (rain > 100 || slope > 100 || soil > 100 || vibration > 100)
                    throw ThresholdOverflowException("A sensor reading exceeded the allowed 0-100 range.");
                stations.emplace_back(id, region);
                stations.back().addSensor(id + "-P");
                probes.push_back(new AutonomousHybridProbe(id + "-P", region + " Probe", rain, slope, soil, vibration));
                nodes.push_back(probes.back());
                cout << "Station added successfully.\n";
            } else if (choice == 2) {
                cout << "\nStarting network sensor sweep...\n";
                for (size_t i = 0; i < nodes.size(); ++i) {
                    try {
                        nodes[i]->readTelemetry();
                        double risk = nodes[i]->evaluateThreshold();
                        if (risk > 100) throw ThresholdOverflowException("Calculated hazard is above 100.");
                        stations[i].updateHazard(risk);
                        regionalRisk[stations[i].getId()] = risk;
                        accumulateTelemetry(accumulatedRisk, risk);
                        EarlyWarningSiren siren(nodes[i]->getStationName());
                        siren.trigger(risk);
                        if (risk >= 30) {
                            IncidentRecord record{};
                            strncpy(record.stationId, stations[i].getId().c_str(), sizeof(record.stationId) - 1);
                            strncpy(record.region, nodes[i]->getStationName().c_str(), sizeof(record.region) - 1);
                            record.hazard = risk;
                            record.alertLevel = risk >= 75 ? 4 : risk >= 55 ? 3 : 2;
                            if (!logger.save(record)) throw TelemetryChecksumMismatch("Incident could not be verified after writing to disk.");
                        }
                    } catch (const exception& error) {
                        cerr << "Sensor warning: " << error.what() << '\n';
                    }
                }
                cout << "Sensor sweep completed.\n";
            } else if (choice == 3) {
                cout << '\n';
                cout << tableHeader;
                for_each(stations.begin(), stations.end(), [](const SensorStation& station) { cout << station << '\n'; });
                vector<SensorStation> priority = stations;
                sort(priority.begin(), priority.end(), HazardPriority());
                cout << "\nPriority evacuation review (risk 55 or above):\n";
                for (const auto& station : priority)
                    if (EvacuationRoute()(station)) cout << "  Review route near " << station.getId() << " (risk " << station.getHazard() << ")\n";
                if (priority.empty()) cout << "  No stations registered.\n";
            } else if (choice == 4) {
                logger.showAll();
            } else if (choice == 5) {
                if (probes.empty()) cout << "No probes available.\n";
                else TelemetryAuditor::inspect(*probes.front());
            } else if (choice == 6) {
                cout << "Active stations: " << SensorStation::getActiveStations() << '\n';
                cout << "Global alert level: " << EarlyWarningSiren::getGlobalAlertLevel() << " (1=LOW, 2=MODERATE, 3=HIGH, 4=CRITICAL)\n";
                cout << "Average accumulated risk readings: " << (nodes.empty() ? 0 : accumulatedRisk / nodes.size()) << '\n';
                cout << "Tracked station entries: " << regionalRisk.size() << '\n';
            } else if (choice == 0) {
                cout << "Closing monitoring system...\n";
            } else {
                cout << "Please choose an option from the menu.\n";
            }
        } catch (const exception& error) {
            cerr << "Error: " << error.what() << '\n';
        }
    } while (choice != 0);

    for (auto* node : nodes) delete node;
    nodes.clear();
    probes.clear();
    return 0;
}
