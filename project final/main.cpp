// ============================================================================
// Smart Drone Delivery Management System - Phase 3: DEHRADUN EDITION
//
// Everything in this program is a SIMULATION. There is no real GPS, no live
// weather, no real drone hardware and no real charging. All data is generated
// inside the program, so it runs start-to-finish without any keyboard input.
//
// What is new compared with Phase 3
//   * The city is Dehradun. Every location has an approximate latitude and
//     longitude (area level, not surveyed), and route lengths are computed from
//     those coordinates with the haversine formula.
//   * Pickup points are local shops, pharmacies and hospital pharmacies
//     (e.g. "Paltan Bazaar General Store") instead of generic names like
//     "Market" or "Hospital". Destinations are Dehradun localities.
//   * Every request carries the item being delivered (medicines, groceries...).
//   * Routes between places are generated from the map (nearest neighbours),
//     then the rules below are applied exactly as before.
//   * The replay JSON now also contains coordinates and the route list, so the
//     3D page draws Dehradun from the file itself.
//
// Build:  g++ -std=c++11 -Wall -Wextra -pedantic main.cpp -o drone
// Run  :  ./drone
// Output: delivery_history.csv and simulation_replay.json (next to the program)
// ============================================================================

#include <iostream>
#include <vector>=
#include <string>
#include <queue>
#include <unordered_map>
#include <set>
#include <algorithm>
#include <limits>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <sstream>
#include <map>
#include <cstdlib>

using namespace std;

// ---------------------------------------------------------------------------
// Global constants
// ---------------------------------------------------------------------------
const double INF = numeric_limits<double>::max();
const double EPSILON = 1e-9;

// Rule: the drone must hold 20% MORE energy than the mission needs.
//   required battery = mission energy * (1 + 0.20)
// Set the switch below to true to use the stricter reading instead:
//   required battery = mission energy + 20 percentage points
double SAFETY_RESERVE = 0.20;  
const bool RESERVE_AS_ABSOLUTE_BATTERY = false;

const double CITY_MAX_ALTITUDE = 150.0;     // city-wide regulatory ceiling (m)
const double CHARGE_RATE_PER_MINUTE = 2.0;  // simulated: battery % gained per minute
const double CHARGE_MINUTES = 30.0;         // simulated: length of one charging session
const double CORRIDOR_FACTOR = 1.15;        // flight corridors are ~15% longer than a straight line
const int    NEIGHBOURS_PER_PLACE = 3;      // each place is linked to its 3 nearest places
const char* const HISTORY_FILE_NAME = "delivery_history.csv";
const char* const REPLAY_FILE_NAME = "simulation_replay.json";
const char* const WEB_INPUT_NAME = "web_input.txt";     // written by server.py from the user + manager pages
const char* const WEB_RESULT_NAME = "web_result.json";  // read back by the user + manager pages

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
static string formatNumber(double value, int decimals = 2) {
    ostringstream out;
    out << fixed << setprecision(decimals) << value;
    return out.str();
}

static string csvEscape(const string& text) {
    if (text.find_first_of(",\"\n\r") == string::npos) return text;
    string escaped = "\"";
    for (size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '"') escaped += "\"\"";
        else escaped += text[i];
    }
    escaped += "\"";
    return escaped;
}

static string jsonEscape(const string& text) {
    string out;
    for (size_t i = 0; i < text.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c == '"' || c == '\\') { out += '\\'; out += static_cast<char>(c); }
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c < 0x20) out += ' ';
        else out += static_cast<char>(c);
    }
    return out;
}

// Great-circle distance between two latitude/longitude points, in km.
static double haversineKm(double lat1, double lon1, double lat2, double lon2) {
    const double earthRadiusKm = 6371.0;
    const double toRad = 3.14159265358979323846 / 180.0;
    const double dLat = (lat2 - lat1) * toRad;
    const double dLon = (lon2 - lon1) * toRad;
    const double a = sin(dLat / 2) * sin(dLat / 2)
                   + cos(lat1 * toRad) * cos(lat2 * toRad) * sin(dLon / 2) * sin(dLon / 2);
    return 2.0 * earthRadiusKm * asin(sqrt(a));
}

static double requiredBatteryFor(double missionEnergy) {
    if (RESERVE_AS_ABSOLUTE_BATTERY) return missionEnergy + SAFETY_RESERVE * 100.0;
    return missionEnergy * (1.0 + SAFETY_RESERVE);
}

// ---------------------------------------------------------------------------
// Graph data structures
// ---------------------------------------------------------------------------
struct Edge {
    int to;
    double distance;
    int risk;                 // 0 (low) to 10 (high)
    double altitude;          // planned altitude in metres
    bool restricted;
};

// One route, remembered once (the adjacency list stores it twice, once per end).
struct EdgeRecord {
    int u;
    int v;
    double distance;
    int risk;
    double altitude;
    bool restricted;
};

// One place on the map.
//   type: HUB, STORE, MEDICAL, HOSPITAL, AREA, NOFLY (airport) or ISOLATED
struct LocationInfo {
    string name;
    string type;
    double lat;
    double lon;
    double flightAltitude;    // clearance needed around this place (m)
    int risk;                 // 0..10, how busy / hazardous the surroundings are
};

struct RouteResult {
    bool found;
    double totalDistance;
    double totalRisk;
    double totalAltitude;
    double peakAltitude;
    double routeCost;
    vector<int> path;

    RouteResult() : found(false), totalDistance(0), totalRisk(0),
                    totalAltitude(0), peakAltitude(0), routeCost(0) {}
};

class CityMap {
private:
    vector<LocationInfo> locations;
    vector<vector<Edge> > adj;
    vector<EdgeRecord> edgeRecords;
    double riskWeight;
    double altitudeWeight;
    double maxAllowedAltitude;

    bool canHaveAutoRoutes(int i) const {
        return locations[i].type != "NOFLY" && locations[i].type != "ISOLATED";
    }

public:
    CityMap() : riskWeight(1.0), altitudeWeight(0.01),
                maxAllowedAltitude(CITY_MAX_ALTITUDE) {}

    int size() const { return static_cast<int>(locations.size()); }

    bool validLocation(int index) const { return index >= 0 && index < size(); }

    const string& getLocationName(int index) const {
        static const string unknown = "Unknown";
        return validLocation(index) ? locations[index].name : unknown;
    }

    const LocationInfo& getInfo(int index) const { return locations[index]; }
    const vector<EdgeRecord>& getEdgeRecords() const { return edgeRecords; }

    // Index of a place by exact name, or -1 if it does not exist.
    int findLocation(const string& name) const {
        for (int i = 0; i < size(); ++i)
            if (locations[i].name == name) return i;
        return -1;
    }

    void setRouteWeights(double rw, double aw, double maxAlt) {
        riskWeight = rw;
        altitudeWeight = aw;
        maxAllowedAltitude = maxAlt;
    }

    int addLocation(const string& name, const string& type, double lat, double lon,
                    double flightAltitude, int risk) {
        LocationInfo info;
        info.name = name;
        info.type = type;
        info.lat = lat;
        info.lon = lon;
        info.flightAltitude = flightAltitude;
        info.risk = risk;
        locations.push_back(info);
        adj.push_back(vector<Edge>());
        return size() - 1;
    }

    double straightDistanceKm(int a, int b) const {
        return haversineKm(locations[a].lat, locations[a].lon,
                           locations[b].lat, locations[b].lon);
    }

    bool hasRoute(int u, int v) const {
        if (!validLocation(u) || !validLocation(v)) return false;
        for (size_t i = 0; i < adj[u].size(); ++i)
            if (adj[u][i].to == v) return true;
        return false;
    }

    // Adds a two-way route. Returns false (and adds nothing) if the data is invalid.
    bool addRoute(int u, int v, double distance, int risk,
                  double altitude, bool restricted) {
        if (!validLocation(u) || !validLocation(v) || u == v) return false;
        if (distance <= 0 || risk < 0 || risk > 10 || altitude < 0) return false;
        Edge a = {v, distance, risk, altitude, restricted};
        Edge b = {u, distance, risk, altitude, restricted};
        adj[u].push_back(a);
        adj[v].push_back(b);
        EdgeRecord rec = {u, v, distance, risk, altitude, restricted};
        edgeRecords.push_back(rec);
        return true;
    }

    // Open route whose length, altitude and risk come from the two places.
    bool addAutoRoute(int u, int v) {
        if (hasRoute(u, v)) return true;
        const double distance = straightDistanceKm(u, v) * CORRIDOR_FACTOR;
        const double altitude = max(locations[u].flightAltitude, locations[v].flightAltitude);
        const double riskValue = (locations[u].risk + locations[v].risk) / 2.0 + distance / 8.0;
        int risk = static_cast<int>(floor(riskValue + 0.5));
        if (risk < 0) risk = 0;
        if (risk > 10) risk = 10;
        return addRoute(u, v, distance, risk, altitude, false);
    }

    // Links every place to its nearest neighbours, then makes sure every
    // flyable place can be reached from place 0 (the hub) by open routes.
    // NOFLY and ISOLATED places get no automatic routes.
    void buildAutoRoutes(int neighbours) {
        vector<int> nodes;
        for (int i = 0; i < size(); ++i)
            if (canHaveAutoRoutes(i)) nodes.push_back(i);

        for (size_t i = 0; i < nodes.size(); ++i) {
            vector<pair<double, int> > byDistance;
            for (size_t j = 0; j < nodes.size(); ++j) {
                if (i == j) continue;
                byDistance.push_back(make_pair(straightDistanceKm(nodes[i], nodes[j]), nodes[j]));
            }
            sort(byDistance.begin(), byDistance.end());
            for (int k = 0; k < neighbours && k < static_cast<int>(byDistance.size()); ++k)
                addAutoRoute(nodes[i], byDistance[k].second);
        }

        // Connectivity repair: keep joining the closest unreachable place.
        for (;;) {
            vector<bool> reached(size(), false);
            queue<int> bfs;
            reached[0] = true;
            bfs.push(0);
            while (!bfs.empty()) {
                const int u = bfs.front();
                bfs.pop();
                for (size_t i = 0; i < adj[u].size(); ++i) {
                    const Edge& e = adj[u][i];
                    if (e.restricted || reached[e.to]) continue;
                    reached[e.to] = true;
                    bfs.push(e.to);
                }
            }
            double bestDistance = INF;
            int bestA = -1, bestB = -1;
            for (size_t i = 0; i < nodes.size(); ++i) {
                if (!reached[nodes[i]]) continue;
                for (size_t j = 0; j < nodes.size(); ++j) {
                    if (reached[nodes[j]]) continue;
                    const double d = straightDistanceKm(nodes[i], nodes[j]);
                    if (d < bestDistance) { bestDistance = d; bestA = nodes[i]; bestB = nodes[j]; }
                }
            }
            if (bestA < 0) break;               // everything is connected
            addAutoRoute(bestA, bestB);
        }
    }

    void displayMap() const {
        cout << "\n========== DEHRADUN MAP (" << size() << " places, "
             << edgeRecords.size() << " routes) ==========\n";
        for (int i = 0; i < size(); ++i) {
            cout << "[" << i << "] " << locations[i].name << " <" << locations[i].type << "> -> ";
            if (adj[i].empty()) cout << "No connected routes";
            for (size_t j = 0; j < adj[i].size(); ++j) {
                const Edge& e = adj[i][j];
                cout << locations[e.to].name << " (" << e.distance << " km, risk "
                     << e.risk << ", " << e.altitude << " m, "
                     << (e.restricted ? "RESTRICTED" : "OPEN") << ")";
                if (j + 1 < adj[i].size()) cout << " | ";
            }
            cout << "\n";
        }
    }

    // Dijkstra minimises a non-negative combined edge cost:
    //     distance + riskWeight*risk + altitudeWeight*altitude
    // An edge is SKIPPED if it is restricted, or if its altitude is above the
    // lower of (city ceiling, this drone's own maximum altitude).
    RouteResult shortestRoute(int source, int destination, double droneMaxAltitude) const {
        RouteResult result;
        if (!validLocation(source) || !validLocation(destination)) return result;

        const double altitudeLimit = min(maxAllowedAltitude, droneMaxAltitude);
        const int n = size();
        vector<double> cost(n, INF), distance(n, 0), risk(n, 0), altitude(n, 0), peak(n, 0);
        vector<int> parent(n, -1);
        typedef pair<double, int> QueueItem;
        priority_queue<QueueItem, vector<QueueItem>, greater<QueueItem> > pq;

        cost[source] = 0;
        pq.push(make_pair(0.0, source));

        while (!pq.empty()) {
            const double currentCost = pq.top().first;
            const int u = pq.top().second;
            pq.pop();

            if (currentCost > cost[u]) continue;
            if (u == destination) break;

            for (size_t i = 0; i < adj[u].size(); ++i) {
                const Edge& e = adj[u][i];
                if (e.restricted) continue;
                if (e.altitude > altitudeLimit) continue;

                const double edgeCost = e.distance + riskWeight * e.risk
                                      + altitudeWeight * e.altitude;
                const double candidate = cost[u] + edgeCost;
                if (candidate < cost[e.to]) {
                    cost[e.to] = candidate;
                    distance[e.to] = distance[u] + e.distance;
                    risk[e.to] = risk[u] + e.risk;
                    altitude[e.to] = altitude[u] + e.altitude;
                    peak[e.to] = max(peak[u], e.altitude);
                    parent[e.to] = u;
                    pq.push(make_pair(candidate, e.to));
                }
            }
        }

        if (cost[destination] == INF) return result;

        vector<int> reversePath;
        int current = destination;
        while (current != -1) {
            reversePath.push_back(current);
            current = parent[current];
        }
        reverse(reversePath.begin(), reversePath.end());

        result.found = true;
        result.path = reversePath;
        result.routeCost = cost[destination];
        result.totalDistance = distance[destination];
        result.totalRisk = risk[destination];
        result.totalAltitude = altitude[destination];
        result.peakAltitude = peak[destination];
        return result;
    }

    // Independent self-check: every hop of the path must be an open edge within
    // the altitude limit.
    bool routeIsPermitted(const RouteResult& route, double droneMaxAltitude) const {
        if (!route.found || route.path.empty()) return false;
        const double altitudeLimit = min(maxAllowedAltitude, droneMaxAltitude);
        for (size_t i = 0; i + 1 < route.path.size(); ++i) {
            const int u = route.path[i];
            const int v = route.path[i + 1];
            if (!validLocation(u) || !validLocation(v)) return false;
            bool hopOk = false;
            for (size_t j = 0; j < adj[u].size(); ++j) {
                const Edge& e = adj[u][j];
                if (e.to == v && !e.restricted && e.altitude <= altitudeLimit) {
                    hopOk = true;
                    break;
                }
            }
            if (!hopOk) return false;
        }
        return true;
    }

    void printRoute(const RouteResult& route) const {
        if (!route.found) {
            cout << "No permitted route available.\n";
            return;
        }
        for (size_t i = 0; i < route.path.size(); ++i) {
            cout << locations[route.path[i]].name;
            if (i + 1 < route.path.size()) cout << " -> ";
        }
        cout << "\n      Distance: " << route.totalDistance << " km"
             << " | Risk total: " << route.totalRisk
             << " | Peak altitude: " << route.peakAltitude << " m"
             << " | Route cost: " << route.routeCost << "\n";
    }
};

// ---------------------------------------------------------------------------
// Drones and requests
// ---------------------------------------------------------------------------
struct Drone {
    int id;
    string name;
    double battery;
    double energyPerKm;
    double maxAltitude;
    int currentLocation;
    bool available;
    bool charging;
    int deliveriesCompleted;
    double energyConsumed;
    double distanceFlown;

    Drone() : id(0), battery(0), energyPerKm(0), maxAltitude(0), currentLocation(0),
              available(true), charging(false), deliveriesCompleted(0),
              energyConsumed(0), distanceFlown(0) {}
};

struct DeliveryRequest {
    int requestId;
    string customerName;
    string item;             // what is being delivered
    int pickupLocation;      // a shop / pharmacy
    int destinationLocation; // a Dehradun locality
    int priority;            // 1 (low) .. 5 (emergency)
    int waitingTime;         // minutes already waited
};

// Highest priority first; on equal priority the longer wait goes first;
// a final tie-break on request ID keeps the order identical on every machine.
struct RequestComparator {
    bool operator()(const DeliveryRequest& a, const DeliveryRequest& b) const {
        if (a.priority != b.priority) return a.priority < b.priority;
        if (a.waitingTime != b.waitingTime) return a.waitingTime < b.waitingTime;
        return a.requestId > b.requestId;
    }
};

struct Assignment {
    bool routesFound;
    bool feasible;
    int droneId;
    double score;
    double totalDistance;
    double missionEnergy;
    double requiredBattery;
    double risk;
    RouteResult toPickup;
    RouteResult toCustomer;
    RouteResult toHub;

    Assignment() : routesFound(false), feasible(false), droneId(-1), score(INF),
                   totalDistance(0), missionEnergy(0), requiredBattery(0), risk(0) {}
};

// ---------------------------------------------------------------------------
// The main system
// ---------------------------------------------------------------------------
class DroneDeliverySystem {
private:
    CityMap city;
    unordered_map<int, Drone> drones;
    vector<DeliveryRequest> generatedRequests;
    priority_queue<DeliveryRequest, vector<DeliveryRequest>, RequestComparator> requests;
    set<int> processedRequestIds;
    int hubLocation;
    double riskWeight;
    int successfulDeliveries;
    int failedRequests;
    double totalDistanceTravelled;
    double totalEnergyConsumed;
    ofstream historyFile;
    vector<string> replayEntries;
    vector<Drone> initialDrones;

    // Suitability formula (unchanged from Phase 3). Only READS the drone.
    Assignment evaluateDrone(const Drone& drone, const DeliveryRequest& request) const {
        Assignment a;
        a.droneId = drone.id;
        a.toPickup = city.shortestRoute(drone.currentLocation, request.pickupLocation,
                                        drone.maxAltitude);
        a.toCustomer = city.shortestRoute(request.pickupLocation, request.destinationLocation,
                                          drone.maxAltitude);
        a.toHub = city.shortestRoute(request.destinationLocation, hubLocation,
                                     drone.maxAltitude);

        if (!a.toPickup.found || !a.toCustomer.found || !a.toHub.found) return a;

        if (!city.routeIsPermitted(a.toPickup, drone.maxAltitude) ||
            !city.routeIsPermitted(a.toCustomer, drone.maxAltitude) ||
            !city.routeIsPermitted(a.toHub, drone.maxAltitude)) return a;

        a.routesFound = true;

        a.totalDistance = a.toPickup.totalDistance + a.toCustomer.totalDistance
                        + a.toHub.totalDistance;
        a.risk = a.toPickup.totalRisk + a.toCustomer.totalRisk + a.toHub.totalRisk;
        a.missionEnergy = a.totalDistance * drone.energyPerKm;
        a.requiredBattery = requiredBatteryFor(a.missionEnergy);

        if (drone.battery + EPSILON < a.requiredBattery) return a;

        const double pickupDistance = a.toPickup.totalDistance;
        const double deliveryEnergy = (a.toPickup.totalDistance +
                                      a.toCustomer.totalDistance) * drone.energyPerKm;
        a.score = 2.0 * pickupDistance + 1.5 * deliveryEnergy
                - 0.5 * request.waitingTime + riskWeight * a.risk;
        a.feasible = true;
        return a;
    }

    void writeHistory(const string& line) {
        if (historyFile.is_open()) {
            historyFile << line << "\n";
            historyFile.flush();
        }
    }

    void writeHistoryRow(const DeliveryRequest& r, const string& droneId,
                         const string& distance, const string& energy,
                         const string& batteryBefore, const string& batteryAfter,
                         const string& score, const string& status,
                         const string& reason) {
        ostringstream row;
        row << r.requestId << ","
            << csvEscape(r.customerName) << ","
            << droneId << ","
            << csvEscape(city.getLocationName(r.pickupLocation)) << ","
            << csvEscape(city.getLocationName(r.destinationLocation)) << ","
            << csvEscape(r.item) << ","
            << r.priority << ","
            << distance << ","
            << energy << ","
            << batteryBefore << ","
            << batteryAfter << ","
            << score << ","
            << status << ","
            << reason;
        writeHistory(row.str());
    }

    static string pathToJson(const RouteResult& route) {
        ostringstream out;
        out << "[";
        for (size_t i = 0; i < route.path.size(); ++i) {
            if (i > 0) out << ",";
            out << route.path[i];
        }
        out << "]";
        return out.str();
    }

    void addReplayEntry(const DeliveryRequest& r, const string& status, const string& reason,
                        int droneId, const Assignment* best,
                        double batteryBefore, double batteryAfter, double energy) {
        ostringstream e;
        e << "{\"id\": " << r.requestId
          << ", \"customer\": \"" << jsonEscape(r.customerName) << "\""
          << ", \"item\": \"" << jsonEscape(r.item) << "\""
          << ", \"pickup\": " << r.pickupLocation
          << ", \"destination\": " << r.destinationLocation
          << ", \"priority\": " << r.priority
          << ", \"waiting\": " << r.waitingTime
          << ", \"status\": \"" << status << "\""
          << ", \"reason\": \"" << reason << "\""
          << ", \"droneId\": " << droneId
          << ", \"distance\": " << formatNumber(best ? best->totalDistance : 0.0, 4)
          << ", \"energy\": " << formatNumber(energy, 4)
          << ", \"batteryBefore\": " << formatNumber(batteryBefore, 4)
          << ", \"batteryAfter\": " << formatNumber(batteryAfter, 4)
          << ", \"score\": " << formatNumber(best ? best->score : 0.0, 4)
          << ", \"toPickup\": " << (best ? pathToJson(best->toPickup) : string("[]"))
          << ", \"toCustomer\": " << (best ? pathToJson(best->toCustomer) : string("[]"))
          << ", \"toHub\": " << (best ? pathToJson(best->toHub) : string("[]"))
          << "}";
        replayEntries.push_back(e.str());
    }

    void chargeDrone(Drone& d) {
        d.charging = true;
        d.available = false;
        const double before = d.battery;
        d.battery = min(100.0, d.battery + CHARGE_RATE_PER_MINUTE * CHARGE_MINUTES);
        cout << "  [CHARGING] " << d.name << " charges at the hub for "
             << CHARGE_MINUTES << " min (simulated): " << before << "% -> "
             << d.battery << "%\n";
        d.charging = false;
        d.available = true;
        cout << "  [READY] " << d.name << " is AVAILABLE again at "
             << city.getLocationName(d.currentLocation) << ".\n";
    }

    void flyLeg(Drone& d, const RouteResult& leg, int toLocation, const string& label) {
        const double energy = leg.totalDistance * d.energyPerKm;
        d.battery -= energy;
        if (d.battery < 0) d.battery = 0;
        d.currentLocation = toLocation;
        d.distanceFlown += leg.totalDistance;
        cout << "  [" << label << "] flew " << leg.totalDistance << " km, used "
             << energy << "% -> battery " << d.battery << "%\n";
    }

    void executeDelivery(Drone& d, const DeliveryRequest& request, const Assignment& best) {
        const double batteryBefore = d.battery;
        d.available = false;

        cout << "  [ASSIGNED] " << d.name << " (ID " << d.id << ") is now BUSY.\n";
        flyLeg(d, best.toPickup, request.pickupLocation, "TO PICKUP");
        cout << "  [PICKUP] " << request.item << " collected at "
             << city.getLocationName(request.pickupLocation) << ".\n";
        flyLeg(d, best.toCustomer, request.destinationLocation, "TO CUSTOMER");
        cout << "  [DELIVERED] " << request.item << " delivered to " << request.customerName
             << " in " << city.getLocationName(request.destinationLocation) << ".\n";
        flyLeg(d, best.toHub, hubLocation, "RETURN TO HUB");

        const double batteryAfter = d.battery;
        const double energyUsed = batteryBefore - batteryAfter;
        cout << "  [BATTERY] before " << batteryBefore << "%, after " << batteryAfter
             << "%, mission energy " << energyUsed << "%, required incl. reserve "
             << best.requiredBattery << "%\n";

        d.deliveriesCompleted++;
        d.energyConsumed += energyUsed;
        totalDistanceTravelled += best.totalDistance;
        totalEnergyConsumed += energyUsed;
        ++successfulDeliveries;
        addReplayEntry(request, "SUCCESS", "", d.id, &best, batteryBefore, batteryAfter, energyUsed);

        writeHistoryRow(request, to_string(d.id), formatNumber(best.totalDistance),
                        formatNumber(energyUsed), formatNumber(batteryBefore),
                        formatNumber(batteryAfter), formatNumber(best.score),
                        "SUCCESS", "");

        chargeDrone(d);
    }

    // Restricted shortcut between two named places (e.g. through the Cantonment).
    bool addRestrictedRoute(const string& from, const string& to, int risk, double altitude) {
        const int u = city.findLocation(from);
        const int v = city.findLocation(to);
        if (u < 0 || v < 0) return false;
        return city.addRoute(u, v, city.straightDistanceKm(u, v) * CORRIDOR_FACTOR,
                             risk, altitude, true);
    }

public:
    DroneDeliverySystem() : hubLocation(0), riskWeight(1.0),
        successfulDeliveries(0), failedRequests(0),
        totalDistanceTravelled(0), totalEnergyConsumed(0) {
        historyFile.open(HISTORY_FILE_NAME);
        if (historyFile.is_open()) {
            historyFile << "RequestID,Customer,DroneID,Pickup,Destination,Item,Priority,"
                           "DistanceKM,EnergyPercent,BatteryBeforePercent,"
                           "BatteryAfterPercent,Score,Status,FailureReason\n";
        } else {
            cout << "WARNING: could not create " << HISTORY_FILE_NAME
                 << ". Results will be shown on screen only.\n";
        }
    }

    ~DroneDeliverySystem() {
        if (historyFile.is_open()) historyFile.close();
    }

    // ----- Step 1: city ------------------------------------------------------
    // Coordinates are approximate, area-level positions for the simulation.
    // Shop names are representative local business types for each locality.
    bool initializeCity() {
        struct PlaceSpec {
            const char* name; const char* type;
            double lat; double lon; double altitude; int risk;
        };
        const PlaceSpec places[] = {
            // ---- Central dispatch hub (index 0) --------------------------------
            {"Clock Tower Hub (Ghanta Ghar)",  "HUB",      30.3244, 78.0415,  50, 1},

            // ---- Local shops, pharmacies and hospital pharmacies (pickups) -----
            {"Paltan Bazaar General Store",    "STORE",    30.3236, 78.0386,  55, 2},
            {"Astley Hall Bakery",             "STORE",    30.3265, 78.0472,  55, 1},
            {"Rajpur Road Medical Store",      "MEDICAL",  30.3420, 78.0560,  60, 2},
            {"Doon Hospital Pharmacy",         "HOSPITAL", 30.3208, 78.0335,  55, 2},
            {"Max Hospital Pharmacy",          "HOSPITAL", 30.3470, 78.0640,  65, 2},
            {"Clement Town Kirana Store",      "STORE",    30.2685, 78.0030,  70, 1},
            {"ISBT Chemist",                   "MEDICAL",  30.2890, 78.0075,  65, 2},
            {"Ballupur Chowk Medical Store",   "MEDICAL",  30.3335, 78.0150,  65, 2},
            {"Prem Nagar Bazaar Store",        "STORE",    30.3290, 77.9865,  70, 1},
            {"Dalanwala Sweet Shop",           "STORE",    30.3268, 78.0545,  60, 1},
            {"Karanpur Pharmacy",              "MEDICAL",  30.3295, 78.0352,  60, 2},
            {"Patel Nagar Grocery Store",      "STORE",    30.3152, 78.0212,  60, 1},
            {"Vasant Vihar Medical Store",     "MEDICAL",  30.3360, 78.0245,  65, 1},
            {"Jakhan Fresh Mart",              "STORE",    30.3645, 78.0712,  85, 1},
            {"Raipur Road Dairy and Kirana",   "STORE",    30.3150, 78.0960,  80, 1},
            {"Sahastradhara Road Chemist",     "MEDICAL",  30.3555, 78.1020,  90, 1},
            {"Mothrowala Kirana Store",        "STORE",    30.2805, 78.0405,  70, 1},
            {"Harrawala Hardware Store",       "STORE",    30.2870, 78.0610,  70, 1},
            {"Selaqui Industrial Supply Store","STORE",    30.3565, 77.8925,  75, 2},
            {"Doiwala Medical Store",          "MEDICAL",  30.1860, 78.1210,  85, 1},
            {"Kaulagarh Road Pharmacy",        "MEDICAL",  30.3490, 78.0340,  65, 2},
            {"Rispana Electronics Shop",       "STORE",    30.3005, 78.0455,  65, 2},
            {"Chakrata Road Medical Store",    "MEDICAL",  30.3380, 78.0020,  70, 2},
            {"Nehru Colony Stationery Shop",   "STORE",    30.3375, 78.0310,  60, 1},
            {"Bidholi Campus Store",           "STORE",    30.4135, 77.9690,  75, 1},

            // ---- Localities (delivery destinations) -----------------------------
            {"Rajpur",                         "AREA",     30.3920, 78.0850, 105, 3},
            {"Jakhan",                         "AREA",     30.3668, 78.0690,  85, 2},
            {"Dalanwala",                      "AREA",     30.3235, 78.0585,  60, 1},
            {"Race Course",                    "AREA",     30.3130, 78.0465,  60, 1},
            {"Patel Nagar",                    "AREA",     30.3195, 78.0265,  60, 1},
            {"Vasant Vihar",                   "AREA",     30.3320, 78.0235,  65, 1},
            {"Ballupur",                       "AREA",     30.3350, 78.0105,  65, 2},
            {"Karanpur",                       "AREA",     30.3265, 78.0320,  60, 2},
            {"Prem Nagar",                     "AREA",     30.3260, 77.9815,  70, 2},
            {"Clement Town",                   "AREA",     30.2640, 77.9990,  70, 1},
            {"Majra",                          "AREA",     30.3070, 78.0080,  65, 2},
            {"Mothrowala",                     "AREA",     30.2780, 78.0360,  70, 1},
            {"Harrawala",                      "AREA",     30.2830, 78.0690,  70, 1},
            {"Raipur",                         "AREA",     30.3080, 78.0990,  80, 1},
            {"Sahastradhara",                  "AREA",     30.3830, 78.1240, 125, 3},
            {"Mussoorie Diversion",            "AREA",     30.3535, 78.0610,  70, 2},
            {"Bidholi",                        "AREA",     30.4110, 77.9660,  75, 1},
            {"Selaqui",                        "AREA",     30.3590, 77.8860,  75, 2},
            {"Doiwala",                        "AREA",     30.1830, 78.1190,  85, 1},
            {"Maldevta",                       "AREA",     30.4250, 78.1350, 140, 4},
            {"Kaulagarh",                      "AREA",     30.3515, 78.0300,  65, 1},
            {"Nehru Colony",                   "AREA",     30.3430, 78.0260,  60, 1},
            {"Chakrata Road",                  "AREA",     30.3400, 77.9980,  70, 2},
            {"Rispana",                        "AREA",     30.2965, 78.0410,  65, 2},
            {"Ajabpur",                        "AREA",     30.2990, 78.0200,  65, 1},
            {"Dharampur",                      "AREA",     30.3190, 78.0090,  65, 2},

            // ---- Special zones ---------------------------------------------------
            // Jolly Grant Airport: airspace is closed, reachable only on restricted routes.
            {"Jolly Grant Airport Zone",       "NOFLY",    30.1895, 78.1810, 120, 9},
            // Forest-edge village with no approved drone corridor: deliberately disconnected.
            {"Asarodi Forest Edge",            "ISOLATED", 30.3750, 77.8450, 100, 5}
        };
        const size_t count = sizeof(places) / sizeof(places[0]);
        for (size_t i = 0; i < count; ++i)
            city.addLocation(places[i].name, places[i].type, places[i].lat,
                             places[i].lon, places[i].altitude, places[i].risk);
        hubLocation = city.findLocation("Clock Tower Hub (Ghanta Ghar)");

        // Restricted routes are added FIRST so the automatic routes never replace them.
        bool ok = true;
        // Shorter, but they cut through the Cantonment / IMA area: always refused.
        ok &= addRestrictedRoute("Clock Tower Hub (Ghanta Ghar)", "Prem Nagar",   6, 70);
        ok &= addRestrictedRoute("Clock Tower Hub (Ghanta Ghar)", "Clement Town", 6, 80);
        // Jolly Grant Airport: reachable only through restricted airspace.
        ok &= addRestrictedRoute("Jolly Grant Airport Zone", "Doiwala", 8, 120);
        ok &= addRestrictedRoute("Jolly Grant Airport Zone", "Clock Tower Hub (Ghanta Ghar)", 9, 130);

        city.buildAutoRoutes(NEIGHBOURS_PER_PLACE);

        if (!ok || hubLocation < 0) {
            cout << "ERROR: city generation contained an invalid route or place.\n";
            return false;
        }
        riskWeight = 1.0;
        city.setRouteWeights(riskWeight, 0.01, CITY_MAX_ALTITUDE);
        city.displayMap();
        return true;
    }

    // ----- Step 2: drones ----------------------------------------------------
    void initializeDrones() {
        struct DroneSpec {
            int id; const char* name; double battery; double energyPerKm;
            double maxAltitude; const char* start; bool available;
        };
        const DroneSpec specs[] = {
            {1, "Falcon",  100.0, 2.0, 120.0, "Clock Tower Hub (Ghanta Ghar)", true },
            {2, "Hawk",     90.0, 2.5, 150.0, "Clock Tower Hub (Ghanta Ghar)", true },
            {3, "Sparrow",  60.0, 1.8,  90.0, "Jakhan",                        true },
            {4, "Eagle",   100.0, 3.0, 150.0, "Raipur",                        true },
            {5, "Swift",    30.0, 2.2, 120.0, "Ballupur",                      true },
            {6, "Raven",   100.0, 2.0, 120.0, "Clock Tower Hub (Ghanta Ghar)", false}  // under maintenance
        };
        const size_t count = sizeof(specs) / sizeof(specs[0]);
        for (size_t i = 0; i < count; ++i) {
            Drone d;
            d.id = specs[i].id;
            d.name = specs[i].name;
            d.battery = specs[i].battery;
            d.energyPerKm = specs[i].energyPerKm;
            d.maxAltitude = specs[i].maxAltitude;
            d.currentLocation = city.findLocation(specs[i].start);   // -1 is caught by validateData
            d.available = specs[i].available;
            d.charging = false;
            drones.insert(make_pair(d.id, d));
        }
    }

    // ----- Step 3: requests --------------------------------------------------
    // Pickups are local shops / pharmacies, destinations are Dehradun localities.
    // Every locality below appears as a destination at least once.
    void generateRequests() {
        struct RequestSpec {
            int id; const char* customer; const char* item;
            const char* pickup; const char* destination;
            int priority; int waiting;
        };
        const RequestSpec specs[] = {
            { 1, "Aarav Sharma",    "Cardiac emergency medicines", "Doon Hospital Pharmacy",         "Karanpur",            5, 12},
            { 2, "Priya Singh",     "Birthday cake and bread",     "Astley Hall Bakery",             "Dalanwala",           3, 25},
            { 3, "Rohan Mehta",     "Insulin and glucose strips",  "Max Hospital Pharmacy",          "Mussoorie Diversion", 5,  8},
            { 4, "Neha Verma",      "Weekly groceries",            "Paltan Bazaar General Store",    "Race Course",         2, 40},
            { 5, "Karan Patel",     "School stationery",           "Nehru Colony Stationery Shop",   "Kaulagarh",           1, 55},
            { 6, "Sneha Rawat",     "Antibiotics",                 "Rajpur Road Medical Store",      "Rajpur",              4, 30},
            { 7, "Vikram Negi",     "Airport staff parcel",        "Doon Hospital Pharmacy",         "Jolly Grant Airport Zone", 3, 20},
            { 8, "Anjali Gupta",    "Plumbing fittings",           "Harrawala Hardware Store",       "Mothrowala",          2, 35},
            { 9, "Rahul Joshi",     "Groceries",                   "Paltan Bazaar General Store",    "Asarodi Forest Edge", 4, 15},
            {10, "Divya Bisht",     "Cough syrup",                 "ISBT Chemist",                   "Clement Town",        3, 25},
            {11, "Manish Kumar",    "Milk, curd and kirana",       "Raipur Road Dairy and Kirana",   "Raipur",              1, 60},
            {12, "Pooja Thapa",     "Blood pressure medicines",    "Ballupur Chowk Medical Store",   "Ballupur",            4, 10},
            {13, "Meera Rana",      "Prescription refill",         "Max Hospital Pharmacy",          "Maldevta",            2, 45},
            {14, "Harish Rawat",    "Laptop charger",              "Rispana Electronics Shop",       "Ajabpur",             2, 22},
            {15, "Kavita Bhatt",    "Paracetamol and ORS",         "Vasant Vihar Medical Store",     "Vasant Vihar",        4, 18},
            {16, "Deepak Chauhan",  "Festival sweets",             "Dalanwala Sweet Shop",           "Patel Nagar",         2, 33},
            {17, "Sunita Panwar",   "Groceries",                   "Clement Town Kirana Store",      "Majra",               1, 48},
            {18, "Amit Bisht",      "Child fever medicines",       "Chakrata Road Medical Store",    "Prem Nagar",          5,  6},
            {19, "Ritu Semwal",     "Fruits and vegetables",       "Jakhan Fresh Mart",              "Jakhan",              2, 27},
            {20, "Gaurav Nautiyal", "Machine spare parts",         "Selaqui Industrial Supply Store","Selaqui",             2, 38},
            {21, "Shweta Kandari",  "Asthma inhaler",              "Sahastradhara Road Chemist",     "Sahastradhara",       4, 14},
            {22, "Mohit Dobhal",    "Textbooks",                   "Bidholi Campus Store",           "Bidholi",             1, 52},
            {23, "Rekha Rawat",     "Surgical dressing kit",       "Doiwala Medical Store",          "Doiwala",             5,  9},
            {24, "Sanjay Pundir",   "Thyroid medicines",           "Kaulagarh Road Pharmacy",        "Chakrata Road",       3, 21},
            {25, "Lata Negi",       "Anniversary cake",            "Astley Hall Bakery",             "Dharampur",           3, 29},
            {26, "Yogesh Aswal",    "Diabetes medicines",          "Karanpur Pharmacy",              "Nehru Colony",        4, 17},
            {27, "Nisha Bhandari",  "Groceries",                   "Patel Nagar Grocery Store",      "Harrawala",           1, 44},
            {28, "Tarun Saklani",   "Emergency wound dressing",    "Doon Hospital Pharmacy",         "Rispana",             5,  5}
        };
        const size_t count = sizeof(specs) / sizeof(specs[0]);
        for (size_t i = 0; i < count; ++i) {
            DeliveryRequest r;
            r.requestId = specs[i].id;
            r.customerName = specs[i].customer;
            r.item = specs[i].item;
            r.pickupLocation = city.findLocation(specs[i].pickup);            // -1 caught by validateData
            r.destinationLocation = city.findLocation(specs[i].destination);
            r.priority = specs[i].priority;
            r.waitingTime = specs[i].waiting;
            generatedRequests.push_back(r);
        }
    }

    bool validateData() const {
        bool valid = true;
        if (city.size() < 2 || !city.validLocation(hubLocation)) {
            cout << "VALIDATION ERROR: city or hub is invalid.\n";
            valid = false;
        }
        if (drones.empty()) {
            cout << "VALIDATION ERROR: no drones were created.\n";
            valid = false;
        }
        for (unordered_map<int, Drone>::const_iterator it = drones.begin();
             it != drones.end(); ++it) {
            const Drone& d = it->second;
            if (d.battery < 0 || d.battery > 100 || d.energyPerKm <= 0 ||
                d.maxAltitude <= 0 || !city.validLocation(d.currentLocation)) {
                cout << "VALIDATION ERROR: drone " << d.id << " has invalid data.\n";
                valid = false;
            }
        }
        if (generatedRequests.size() < 10) {
            cout << "VALIDATION ERROR: fewer than 10 requests were generated.\n";
            valid = false;
        }
        set<int> seenIds;
        for (size_t i = 0; i < generatedRequests.size(); ++i) {
            const DeliveryRequest& r = generatedRequests[i];
            if (!seenIds.insert(r.requestId).second) {
                cout << "VALIDATION ERROR: duplicate request ID " << r.requestId << ".\n";
                valid = false;
            }
            if (!city.validLocation(r.pickupLocation) ||
                !city.validLocation(r.destinationLocation) ||
                r.pickupLocation == r.destinationLocation ||
                r.priority < 1 || r.priority > 5 || r.waitingTime < 0) {
                cout << "VALIDATION ERROR: request " << r.requestId
                     << " is invalid (check the shop and locality names).\n";
                valid = false;
            }
        }
        // Coverage report: every locality should receive at least one request.
        set<int> served;
        for (size_t i = 0; i < generatedRequests.size(); ++i)
            served.insert(generatedRequests[i].destinationLocation);
        for (int i = 0; i < city.size(); ++i) {
            const string& type = city.getInfo(i).type;
            if ((type == "AREA" || type == "NOFLY" || type == "ISOLATED") && !served.count(i))
                cout << "NOTE: no delivery request targets " << city.getLocationName(i) << ".\n";
        }
        return valid;
    }

    void queueRequests() {
        for (size_t i = 0; i < generatedRequests.size(); ++i) requests.push(generatedRequests[i]);
        initialDrones.clear();
        const vector<int> ids = sortedDroneIds();
        for (size_t i = 0; i < ids.size(); ++i) initialDrones.push_back(drones.find(ids[i])->second);
    }

    void displayRequestQueue() const {
        cout << "\n========== GENERATED DELIVERY REQUESTS (" << generatedRequests.size()
             << ") ==========\n";
        cout << "Priority scale: 5 = emergency ... 1 = routine\n";
        cout << left << setw(4) << "ID" << setw(17) << "Customer" << setw(33) << "Pickup (shop)"
             << setw(24) << "Destination" << setw(5) << "Pri" << "Wait\n";
        for (size_t i = 0; i < generatedRequests.size(); ++i) {
            const DeliveryRequest& r = generatedRequests[i];
            cout << left << setw(4) << r.requestId << setw(17) << r.customerName
                 << setw(33) << city.getLocationName(r.pickupLocation)
                 << setw(24) << city.getLocationName(r.destinationLocation)
                 << setw(5) << r.priority << r.waitingTime << " min\n";
        }
    }

    void displayDroneStatus(const string& title) const {
        cout << "\n========== " << title << " ==========\n";
        cout << left << setw(5) << "ID" << setw(10) << "Name" << setw(10) << "Battery"
             << setw(12) << "Max alt." << setw(12) << "Energy/km" << setw(34) << "Location"
             << "Status\n";
        vector<int> ids = sortedDroneIds();
        for (size_t i = 0; i < ids.size(); ++i) {
            const Drone& d = drones.find(ids[i])->second;
            const string status = d.charging ? "CHARGING"
                                : (d.available ? "AVAILABLE" : "UNAVAILABLE");
            cout << left << setw(5) << d.id << setw(10) << d.name
                 << setw(10) << (formatNumber(d.battery) + "%")
                 << setw(12) << (formatNumber(d.maxAltitude, 0) + " m")
                 << setw(12) << (formatNumber(d.energyPerKm) + "%")
                 << setw(34) << city.getLocationName(d.currentLocation)
                 << status << "\n";
        }
    }

    vector<int> sortedDroneIds() const {
        vector<int> ids;
        for (unordered_map<int, Drone>::const_iterator it = drones.begin();
             it != drones.end(); ++it) ids.push_back(it->first);
        sort(ids.begin(), ids.end());
        return ids;
    }

    // ----- Steps 4-8: process the whole queue --------------------------------
    void processAllRequests() {
        cout << "\n========== DELIVERY PROCESSING ==========\n";
        const vector<int> droneIds = sortedDroneIds();

        while (!requests.empty()) {
            const DeliveryRequest request = requests.top();
            requests.pop();

            if (!processedRequestIds.insert(request.requestId).second) {
                cout << "Skipping duplicate request " << request.requestId << ".\n";
                continue;
            }

            cout << "\n----------------------------------------------------------\n";
            cout << "Request " << request.requestId << " | " << request.customerName
                 << " | " << request.item << " | priority " << request.priority
                 << " | waited " << request.waitingTime << " min\n";
            cout << "  " << city.getLocationName(request.pickupLocation) << " -> "
                 << city.getLocationName(request.destinationLocation) << "\n";

            Assignment best;
            bool anyAvailable = false;
            bool anyRouteFound = false;
            bool anyBatteryShortfall = false;

            for (size_t i = 0; i < droneIds.size(); ++i) {
                const Drone& d = drones.find(droneIds[i])->second;
                if (!d.available || d.charging) {
                    cout << "  Drone " << d.name << ": skipped (unavailable).\n";
                    continue;
                }
                anyAvailable = true;
                Assignment candidate = evaluateDrone(d, request);
                cout << "  Drone " << d.name << " (battery " << d.battery << "%): ";
                if (!candidate.routesFound) {
                    cout << "no permitted route (restricted zone / altitude / disconnected).\n";
                } else if (!candidate.feasible) {
                    anyRouteFound = true;
                    anyBatteryShortfall = true;
                    cout << "battery too low (needs " << candidate.requiredBattery
                         << "% incl. reserve, mission " << candidate.totalDistance
                         << " km).\n";
                } else {
                    anyRouteFound = true;
                    cout << "feasible, score = " << candidate.score
                         << ", mission distance = " << candidate.totalDistance << " km\n";
                    if (!best.feasible || candidate.score < best.score - EPSILON ||
                        (fabs(candidate.score - best.score) <= EPSILON &&
                         candidate.droneId < best.droneId))
                        best = candidate;
                }
            }

            if (!best.feasible) {
                string reason;
                if (!anyAvailable) reason = "NO_AVAILABLE_DRONE";
                else if (anyBatteryShortfall && anyRouteFound) reason = "INSUFFICIENT_BATTERY";
                else reason = "NO_PERMITTED_ROUTE";
                cout << "  RESULT: FAILED (" << reason << ").\n";
                ++failedRequests;
                writeHistoryRow(request, "", "0.00", "0.00", "", "", "", "FAILED", reason);
                addReplayEntry(request, "FAILED", reason, -1, NULL, 0.0, 0.0, 0.0);
                continue;
            }

            Drone& selected = drones.find(best.droneId)->second;
            cout << "  SELECTED: " << selected.name << " (ID " << selected.id
                 << "), score " << best.score << "\n";
            cout << "    Drone -> Pickup   : "; city.printRoute(best.toPickup);
            cout << "    Pickup -> Customer: "; city.printRoute(best.toCustomer);
            cout << "    Customer -> Hub   : "; city.printRoute(best.toHub);
            cout << "    Total mission distance: " << best.totalDistance << " km | energy "
                 << best.missionEnergy << "% | required with reserve "
                 << best.requiredBattery << "%\n";
            executeDelivery(selected, request, best);
        }
    }

    // ----- Replay export for the 3D web page --------------------------------
    // Writes the map (places + routes) and every decision as JSON.
    void exportReplayJson() const {
        ofstream out(REPLAY_FILE_NAME);
        if (!out.is_open()) {
            cout << "WARNING: could not create " << REPLAY_FILE_NAME << ".\n";
            return;
        }
        out << "{\n  \"city\": \"Dehradun\",\n  \"locations\": [\n";
        for (int i = 0; i < city.size(); ++i) {
            const LocationInfo& l = city.getInfo(i);
            out << "    {\"name\": \"" << jsonEscape(l.name) << "\""
                << ", \"type\": \"" << l.type << "\""
                << ", \"lat\": " << formatNumber(l.lat, 4)
                << ", \"lon\": " << formatNumber(l.lon, 4)
                << ", \"alt\": " << formatNumber(l.flightAltitude, 0) << "}"
                << (i + 1 < city.size() ? "," : "") << "\n";
        }
        out << "  ],\n  \"hub\": " << hubLocation << ",\n  \"edges\": [\n";
        const vector<EdgeRecord>& edges = city.getEdgeRecords();
        for (size_t i = 0; i < edges.size(); ++i) {
            const EdgeRecord& e = edges[i];
            out << "    [" << e.u << ", " << e.v << ", " << formatNumber(e.distance, 9)
                << ", " << e.risk << ", " << formatNumber(e.altitude, 1)
                << ", " << (e.restricted ? 1 : 0) << "]"
                << (i + 1 < edges.size() ? "," : "") << "\n";
        }
        out << "  ],\n  \"drones\": [\n";
        for (size_t i = 0; i < initialDrones.size(); ++i) {
            const Drone& d = initialDrones[i];
            out << "    {\"id\": " << d.id << ", \"name\": \"" << jsonEscape(d.name) << "\""
                << ", \"battery\": " << formatNumber(d.battery, 4)
                << ", \"energyPerKm\": " << formatNumber(d.energyPerKm, 4)
                << ", \"maxAltitude\": " << formatNumber(d.maxAltitude, 1)
                << ", \"location\": " << d.currentLocation
                << ", \"available\": " << (d.available ? "true" : "false") << "}"
                << (i + 1 < initialDrones.size() ? "," : "") << "\n";
        }
        out << "  ],\n  \"requests\": [\n";
        for (size_t i = 0; i < replayEntries.size(); ++i)
            out << "    " << replayEntries[i] << (i + 1 < replayEntries.size() ? "," : "") << "\n";
        out << "  ]\n}\n";
    }

    // ----- WEB SYNC ----------------------------------------------------------
    // web_input.txt (written by server.py from the user + manager pages), one record per line:
    //   SIG|token                          echoed back in web_result.json so the pages can tell
    //                                      which state a result belongs to
    //   CFG|cruiseKmh|reserve|chargeMin|chargeRatePerMin          starting settings
    //   DRONE|id|name|battery|energyPerKm|maxAlt|startPlace|enabled(1/0)   starting fleet
    //   EVT|before|CFG|cruiseKmh|reserve|chargeMin|chargeRate     settings changed ...
    //   EVT|before|ON|id   EVT|before|OFF|id   EVT|before|RCH|id (recharge at hub)
    //   EVT|before|ADD|id|name|battery|energyPerKm|maxAlt|startPlace|enabled
    //   REQ|id|customer|item|pickup|destination|priority|arrivalMinute
    // An EVT line takes effect just BEFORE request number `before` is handled, so the replay
    // sees the fleet and settings exactly as they were when each request arrived.
    // Rules are the same as the web pages: requests are served in arrival order, a busy drone
    // can be queued, a mission = fly, 2 min loading, fly, 1 min hand-over, fly home, then charge.
    struct WebReq { DeliveryRequest r; double at; };
    struct WebEvent { int before; vector<string> f; };   // f = the fields after "EVT|before"
    struct WebState {
        map<int, double> freeAt, bat;
        map<int, int> loc;
        map<int, bool> on;
    };
    vector<WebReq> webReqs;
    vector<WebEvent> webEvents;
    string webSig;
    double webSpd = 40.0, webChg = 30.0, webRate = 2.0;

    static vector<string> splitBar(const string& line) {
        vector<string> out;
        string cur;
        for (size_t i = 0; i < line.size(); ++i) {
            if (line[i] == '|') { out.push_back(cur); cur.clear(); }
            else cur += line[i];
        }
        out.push_back(cur);
        return out;
    }

    // Builds a drone from f[o..o+6] = id, name, battery, energyPerKm, maxAlt, startPlace, enabled.
    bool parseDrone(const vector<string>& f, size_t o, Drone& d) const {
        if (f.size() < o + 7) return false;
        d.id = atoi(f[o].c_str());
        d.name = f[o + 1];
        d.battery = atof(f[o + 2].c_str());
        d.energyPerKm = atof(f[o + 3].c_str());
        d.maxAltitude = atof(f[o + 4].c_str());
        d.currentLocation = city.findLocation(f[o + 5]);
        d.available = (f[o + 6] == "1");
        d.charging = false;
        return d.id > 0 && !d.name.empty() && d.battery >= 0 && d.battery <= 100 &&
               d.energyPerKm > 0 && d.maxAltitude > 0 && city.validLocation(d.currentLocation);
    }

    // Returns false (and changes nothing) when there is no usable web input; the caller
    // then runs the built-in 28-request simulation instead.
    bool loadWebInput(const char* file) {
        ifstream in(file);
        if (!in.is_open()) return false;

        bool haveCfg = false;
        double spd = 40.0, reserve = SAFETY_RESERVE, chg = 30.0, rate = 2.0;
        string sig;
        map<int, Drone> fleet;
        vector<WebReq> reqs;
        vector<WebEvent> events;
        set<int> seenRequests;

        string line;
        while (getline(in, line)) {
            if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
            const vector<string> f = splitBar(line);
            if (f.empty()) continue;
            if (f[0] == "SIG" && f.size() >= 2) {
                sig = f[1];
            } else if (f[0] == "CFG" && f.size() >= 5) {
                spd = atof(f[1].c_str()); reserve = atof(f[2].c_str());
                chg = atof(f[3].c_str()); rate = atof(f[4].c_str());
                haveCfg = true;
            } else if (f[0] == "DRONE") {
                Drone d;
                if (parseDrone(f, 1, d) && !fleet.count(d.id)) fleet.insert(make_pair(d.id, d));
                else cout << "WARNING: ignored invalid DRONE line in " << file << ".\n";
            } else if (f[0] == "EVT" && f.size() >= 4) {
                WebEvent e;
                e.before = atoi(f[1].c_str());
                e.f.assign(f.begin() + 2, f.end());
                events.push_back(e);
            } else if (f[0] == "REQ" && f.size() >= 8) {
                WebReq w;
                w.r.requestId = atoi(f[1].c_str());
                w.r.customerName = f[2];
                w.r.item = f[3];
                w.r.pickupLocation = city.findLocation(f[4]);
                w.r.destinationLocation = city.findLocation(f[5]);
                w.r.priority = atoi(f[6].c_str());
                w.r.waitingTime = 0;
                w.at = atof(f[7].c_str());
                if (w.r.priority < 1) w.r.priority = 1;
                if (w.r.priority > 5) w.r.priority = 5;
                if (city.validLocation(w.r.pickupLocation) && city.validLocation(w.r.destinationLocation) &&
                    w.r.pickupLocation != w.r.destinationLocation && seenRequests.insert(w.r.requestId).second)
                    reqs.push_back(w);
                else cout << "WARNING: ignored invalid or duplicate REQ " << f[1] << ".\n";
            }
        }
        if (!haveCfg || fleet.empty()) return false;

        // Commit.
        webSpd = spd > 0 ? spd : 40.0;
        SAFETY_RESERVE = (reserve >= 0 && reserve <= 1) ? reserve : 0.20;
        webChg = chg >= 0 ? chg : 30.0;
        webRate = rate >= 0 ? rate : 2.0;
        webSig = sig;
        drones.clear();
        for (map<int, Drone>::const_iterator it = fleet.begin(); it != fleet.end(); ++it)
            drones.insert(*it);
        webReqs = reqs;
        webEvents = events;
        generatedRequests.clear();
        for (size_t i = 0; i < webReqs.size(); ++i) generatedRequests.push_back(webReqs[i].r);
        initialDrones.clear();
        const vector<int> ids = sortedDroneIds();
        for (size_t i = 0; i < ids.size(); ++i) initialDrones.push_back(drones.find(ids[i])->second);
        return true;
    }

    void applyWebEvent(const WebEvent& e, WebState& st) {
        const string& kind = e.f[0];
        if (kind == "CFG" && e.f.size() >= 5) {
            const double spd = atof(e.f[1].c_str()), reserve = atof(e.f[2].c_str());
            const double chg = atof(e.f[3].c_str()), rate = atof(e.f[4].c_str());
            if (spd > 0) webSpd = spd;
            if (reserve >= 0 && reserve <= 1) SAFETY_RESERVE = reserve;
            if (chg >= 0) webChg = chg;
            if (rate >= 0) webRate = rate;
            cout << "  [SETTINGS CHANGED] speed " << webSpd << " km/h, reserve "
                 << SAFETY_RESERVE * 100.0 << "%, charge " << webChg << " min\n";
        } else if (kind == "ADD") {
            Drone d;
            if (parseDrone(e.f, 1, d) && !drones.count(d.id)) {
                drones.insert(make_pair(d.id, d));
                initialDrones.push_back(d);
                st.freeAt[d.id] = 0; st.bat[d.id] = d.battery;
                st.loc[d.id] = d.currentLocation; st.on[d.id] = d.available;
                cout << "  [DRONE ADDED] " << d.name << "\n";
            }
        } else if (e.f.size() >= 2) {
            const int id = atoi(e.f[1].c_str());
            if (!drones.count(id)) return;
            if (kind == "ON" || kind == "OFF") {
                st.on[id] = (kind == "ON");
                cout << "  [DRONE " << (kind == "ON" ? "ENABLED" : "DISABLED") << "] "
                     << drones.find(id)->second.name << "\n";
            } else if (kind == "RCH") {
                st.bat[id] = 100.0; st.loc[id] = hubLocation;
                cout << "  [RECHARGED AT HUB] " << drones.find(id)->second.name << "\n";
            }
        }
    }

    void processWebRequests() {
        cout << "\n========== WEB-SYNCED PROCESSING (" << webReqs.size() << " requests from the user page) ==========\n";
        WebState st;
        {
            const vector<int> ids = sortedDroneIds();
            for (size_t i = 0; i < ids.size(); ++i) {
                const Drone& d = drones.find(ids[i])->second;
                st.freeAt[d.id] = 0; st.bat[d.id] = d.battery;
                st.loc[d.id] = d.currentLocation; st.on[d.id] = d.available;
            }
        }
        size_t nextEvent = 0;
        ostringstream res;
        for (size_t k = 0; k < webReqs.size(); ++k) {
            const DeliveryRequest& r = webReqs[k].r;
            const double at = webReqs[k].at;
            while (nextEvent < webEvents.size() && webEvents[nextEvent].before <= r.requestId)
                applyWebEvent(webEvents[nextEvent++], st);

            processedRequestIds.insert(r.requestId);
            cout << "\nRequest " << r.requestId << " | " << r.customerName << " | " << r.item << " | "
                 << city.getLocationName(r.pickupLocation) << " -> " << city.getLocationName(r.destinationLocation) << "\n";

            const vector<int> ids = sortedDroneIds();
            Assignment best;
            bool have = false, bBusy = false, anyOn = false, shortfall = false;
            double bT = 0;
            for (size_t i = 0; i < ids.size(); ++i) {
                Drone d = drones.find(ids[i])->second;
                if (!st.on[d.id]) { cout << "  Drone " << d.name << ": disabled.\n"; continue; }
                anyOn = true;
                const bool busy = st.freeAt[d.id] > at + EPSILON;
                const double t = busy ? st.freeAt[d.id] : at;
                d.currentLocation = st.loc[d.id];
                d.battery = st.bat[d.id];
                Assignment a = evaluateDrone(d, r);
                if (a.routesFound && !a.feasible) shortfall = true;
                cout << "  Drone " << d.name << (busy ? " (busy)" : "") << ": "
                     << (a.feasible ? "feasible, score " + formatNumber(a.score)
                                    : string(a.routesFound ? "battery too low" : "no permitted route")) << "\n";
                if (!a.feasible) continue;
                bool better = !have;
                if (have) {
                    if (busy != bBusy) better = !busy;                       // a free drone beats a busy one
                    else if (busy && fabs(t - bT) > EPSILON) better = t < bT; // otherwise whoever is free first
                    else better = a.score < best.score - EPSILON;            // otherwise the best score
                }
                if (better) { best = a; have = true; bBusy = busy; bT = t; }
            }
            if (res.tellp() > 0) res << ",\n";
            if (!have) {
                const string reason = !anyOn ? "NO_AVAILABLE_DRONE"
                                    : (shortfall ? "INSUFFICIENT_BATTERY" : "NO_PERMITTED_ROUTE");
                cout << "  RESULT: FAILED (" << reason << ")\n";
                ++failedRequests;
                writeHistoryRow(r, "", "0.00", "0.00", "", "", "", "FAILED", reason);
                addReplayEntry(r, "FAILED", reason, -1, NULL, 0.0, 0.0, 0.0);
                res << "    {\"id\": " << r.requestId << ", \"status\": \"FAILED\", \"reason\": \"" << reason
                    << "\", \"droneId\": -1}";
                continue;
            }
            Drone& d = drones.find(best.droneId)->second;
            const double t0 = bBusy ? bT : at, f = 60.0 / webSpd;
            const double t3 = t0 + best.toPickup.totalDistance * f + 2.0 + best.toCustomer.totalDistance * f;
            const double del = t3 + 1.0, ret = del + best.toHub.totalDistance * f;
            const double before = st.bat[d.id], energy = best.missionEnergy;
            st.freeAt[d.id] = ret + webChg;
            st.loc[d.id] = hubLocation;
            st.bat[d.id] = min(100.0, before - energy + webRate * webChg);
            d.deliveriesCompleted++; d.energyConsumed += energy; d.distanceFlown += best.totalDistance;
            totalDistanceTravelled += best.totalDistance; totalEnergyConsumed += energy; ++successfulDeliveries;
            cout << "  SELECTED: " << d.name
                 << (bBusy ? " (queued, starts minute " + formatNumber(t0, 1) + ")" : string(" (available now)"))
                 << " | delivery in " << formatNumber(del - at, 1) << " min | "
                 << formatNumber(best.totalDistance) << " km round trip\n";
            addReplayEntry(r, "SUCCESS", "", d.id, &best, before, before - energy, energy);
            writeHistoryRow(r, to_string(d.id), formatNumber(best.totalDistance), formatNumber(energy),
                            formatNumber(before), formatNumber(before - energy), formatNumber(best.score),
                            "SUCCESS", "");
            res << "    {\"id\": " << r.requestId << ", \"status\": \"SUCCESS\", \"reason\": \"\", \"droneId\": " << d.id
                << ", \"queued\": " << (bBusy ? 1 : 0) << ", \"start\": " << formatNumber(t0, 4)
                << ", \"deliver\": " << formatNumber(del, 4)
                << ", \"distance\": " << formatNumber(best.totalDistance, 4) << "}";
        }
        // Changes made after the last request still count for the final fleet status.
        while (nextEvent < webEvents.size()) applyWebEvent(webEvents[nextEvent++], st);

        const vector<int> ids = sortedDroneIds();
        for (size_t i = 0; i < ids.size(); ++i) {
            Drone& d = drones.find(ids[i])->second;
            d.battery = st.bat[d.id]; d.currentLocation = st.loc[d.id]; d.available = st.on[d.id];
        }
        ofstream out(WEB_RESULT_NAME);
        if (out.is_open())
            out << "{\n  \"sig\": \"" << jsonEscape(webSig) << "\",\n  \"results\": [\n"
                << res.str() << "\n  ]\n}\n";
        else
            cout << "WARNING: could not create " << WEB_RESULT_NAME << ".\n";
    }

    // ----- Step 9: final report ----------------------------------------------
    void displayStatistics() const {
        const int total = static_cast<int>(generatedRequests.size());
        cout << "\n========== FINAL PERFORMANCE REPORT ==========\n";
        cout << "Total requests generated : " << total << "\n";
        cout << "Successful deliveries    : " << successfulDeliveries << "\n";
        cout << "Failed deliveries        : " << failedRequests << "\n";
        cout << "Total distance travelled : " << totalDistanceTravelled << " km\n";
        cout << "Total energy consumed    : " << totalEnergyConsumed << "% (battery points)\n";
        if (total > 0)
            cout << "Delivery success rate    : "
                 << (100.0 * successfulDeliveries / total) << "%\n";
        else
            cout << "Delivery success rate    : N/A (no requests)\n";
        if (successfulDeliveries > 0)
            cout << "Average distance/delivery: "
                 << totalDistanceTravelled / successfulDeliveries << " km\n";

        cout << "\nDrone-wise summary\n";
        cout << left << setw(5) << "ID" << setw(10) << "Name" << setw(12) << "Deliveries"
             << setw(14) << "Distance(km)" << setw(14) << "Energy used" << setw(14)
             << "Final battery" << setw(34) << "Location" << "Availability\n";
        vector<int> ids = sortedDroneIds();
        for (size_t i = 0; i < ids.size(); ++i) {
            const Drone& d = drones.find(ids[i])->second;
            cout << left << setw(5) << d.id << setw(10) << d.name
                 << setw(12) << d.deliveriesCompleted
                 << setw(14) << formatNumber(d.distanceFlown)
                 << setw(14) << (formatNumber(d.energyConsumed) + "%")
                 << setw(14) << (formatNumber(d.battery) + "%")
                 << setw(34) << city.getLocationName(d.currentLocation)
                 << (d.available ? "AVAILABLE" : "UNAVAILABLE") << "\n";
        }

        int droneDeliveryTotal = 0;
        for (unordered_map<int, Drone>::const_iterator it = drones.begin();
             it != drones.end(); ++it) droneDeliveryTotal += it->second.deliveriesCompleted;
        const bool allProcessedOnce =
            static_cast<int>(processedRequestIds.size()) == total &&
            successfulDeliveries + failedRequests == total;
        cout << "\nIntegrity check: every request processed exactly once -> "
             << (allProcessedOnce ? "PASS" : "FAIL") << "\n";
        cout << "Integrity check: drone delivery counts match successes   -> "
             << (droneDeliveryTotal == successfulDeliveries ? "PASS" : "FAIL") << "\n";
    }
};

int main() {
    cout << fixed << setprecision(2);
    cout << "===============================================\n";
    cout << " SMART DRONE DELIVERY MANAGEMENT SYSTEM\n";
    cout << " PHASE 4 - DEHRADUN AUTOMATED SIMULATION\n";
    cout << " (simulated data only: no GPS, weather or real hardware)\n";
    cout << "===============================================\n";

    DroneDeliverySystem system;

    if (!system.initializeCity()) return 1;
    // WEB MODE: if web_input.txt exists, the drones, settings and requests come from the
    // user + manager web pages. Otherwise the original built-in 28-request run is used.
    const bool web = system.loadWebInput(WEB_INPUT_NAME);
    if (web) cout << "WEB MODE: using " << WEB_INPUT_NAME << " (drones, settings and requests from the web pages)\n";
    else {
        system.initializeDrones();
        system.generateRequests();
        if (!system.validateData()) {
            cout << "Generated data failed validation. Simulation stopped.\n";
            return 1;
        }
        system.queueRequests();
    }
    system.displayDroneStatus("INITIAL DRONE STATUS");
    system.displayRequestQueue();

    if (web) system.processWebRequests();
    else system.processAllRequests();

    system.displayDroneStatus("FINAL DRONE STATUS");
    system.displayStatistics();
    system.exportReplayJson();

    cout << "\nDelivery history saved to " << HISTORY_FILE_NAME << ".\n";
    cout << "3D replay data saved to " << REPLAY_FILE_NAME << ".\n";
    cout << "Simulation completed.\n";
    return 0;
}
