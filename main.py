import sys

import folium
from folium.plugins import MarkerCluster

from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp

import math
import numpy as np

import openmeteo_requests
import requests_cache
from retry_requests import retry

import requests

INFINITE_DISTANCE = sys.maxsize

ELEVATION = 1690 + 50
UAV_SPEED = 15
LOCATIONS = [
    (6.827165940029939, 80.6737829437264),
    (6.830345682428665, 80.66613403800328),
    (6.83121392503047, 80.6784070250955),
    (6.83419393032808, 80.66288562664948),
    (6.8297949134706935, 80.65991174493278)
]
NUMBER_OF_POINTS_CONSTANT = 2
ROUTING_DIRECTION_THRESHOLD = 1
WIND_DIRECTION_THRESHOLD = 5
ROUTING_DISTANCE = None
REALTIME_ROUTING = False # realtime routing false means simulation
HANDLE_ELEVATION = False

def calculate_number_of_points(departing_coordinates, arriving_coordinate):
    distance = haversine_m(departing_coordinates[0], departing_coordinates[1], arriving_coordinate[0], arriving_coordinate[1])
    percentage = (distance / ROUTING_DISTANCE) * 100
    return int(percentage*NUMBER_OF_POINTS_CONSTANT)

def calculate_coordinates(departing_coordinates, arriving_coordinates):
    # calculate gradient of the straight line between the two points
    gradient = (departing_coordinates[1] - arriving_coordinates[1]) / (
                departing_coordinates[0] - arriving_coordinates[0])
    intersect = (departing_coordinates[1] - gradient * departing_coordinates[0])
    number_of_points = calculate_number_of_points(departing_coordinates, arriving_coordinates)
    # create points (threshold) between departing and arriving coordinates that are on the straight line
    points_x = np.linspace(departing_coordinates[0], arriving_coordinates[0], number_of_points).tolist()
    points_y = list(map(lambda x: (gradient * x) + intersect, points_x))

    return list(zip(points_x, points_y))

def get_elevation(latitude, longitude):
    response = None
    response = requests.get(f"https://api.open-meteo.com/v1/elevation?latitude={latitude}&longitude={longitude}")
    return response.json()["elevation"][0]

def get_weather(coordinates):
    latitude, longitude = coordinates
    # Setup the Open-Meteo API client with cache and retry on error
    cache_session = requests_cache.CachedSession('.cache', expire_after=3600)
    retry_session = retry(cache_session, retries=5, backoff_factor=0.2)
    openmeteo = openmeteo_requests.Client(session=retry_session)

    # Make sure all required weather variables are listed here
    # The order of variables in hourly or daily is important to assign them correctly below
    url = "https://api.open-meteo.com/v1/forecast"
    params = {
        "latitude": latitude,
        "longitude": longitude,
        "elevation": ELEVATION,
        "current": ["temperature_2m", "relative_humidity_2m", "dew_point_2m", "apparent_temperature",
                    "precipitation_probability", "precipitation", "rain", "showers", "snowfall", "snow_depth",
                    "weather_code", "pressure_msl", "surface_pressure", "cloud_cover", "cloud_cover_low",
                    "cloud_cover_mid", "cloud_cover_high", "visibility", "evapotranspiration",
                    "et0_fao_evapotranspiration", "vapour_pressure_deficit", "wind_speed_10m", "wind_speed_80m",
                    "wind_speed_120m", "wind_speed_180m", "wind_direction_10m", "wind_direction_80m",
                    "wind_direction_120m", "wind_direction_180m", "wind_gusts_10m", "temperature_80m",
                    "temperature_120m", "temperature_180m"],
        "timezone": "Asia/Colombo"
    }
    responses = openmeteo.weather_api(url, params=params)

    # Process current data. The order of variables needs to be the same as requested.
    current = responses[0].Current()

    return current


def bearing_from_coords(lat1, lon1, lat2, lon2):
    """
    Bearing from point (lat1, lon1) to (lat2, lon2), in degrees.
    Angles are in decimal degrees, result is 0–360° clockwise from north.
    """
    # convert to radians
    φ1 = math.radians(lat1)
    φ2 = math.radians(lat2)
    λ1 = math.radians(lon1)
    λ2 = math.radians(lon2)

    dλ = λ2 - λ1

    x = math.sin(dλ) * math.cos(φ2)
    y = math.cos(φ1) * math.sin(φ2) - math.sin(φ1) * math.cos(φ2) * math.cos(dλ)

    θ = math.atan2(x, y)  # bearing in radians (−π, +π]
    brng = math.degrees(θ)  # convert to degrees
    brng = (brng + 360) % 360  # normalize to 0–360

    return brng


def reverse_harvesine(lat_deg, lon_deg, distance, bearing_deg):
    """
    Compute destination point from start point, distance, and bearing
    using a spherical Earth model.

    Parameters
    ----------
    lat_deg : float
        Start latitude in degrees.
    lon_deg : float
        Start longitude in degrees.
    distance : float
        Distance to travel (same units as `radius`).
    bearing_deg : float
        Bearing clockwise from true north, in degrees.
    radius : float, optional
        Sphere radius (default is mean Earth radius in meters).

    Returns
    -------
    (lat2_deg, lon2_deg) : tuple of float
        Destination latitude and longitude in degrees.
    """
    # Convert to radians
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    bearing = math.radians(bearing_deg)

    # Angular distance
    delta = distance / 6371000.0

    # Destination latitude
    lat2 = math.asin(
        math.sin(lat1) * math.cos(delta)
        + math.cos(lat1) * math.sin(delta) * math.cos(bearing)
    )

    # Destination longitude
    lon2 = lon1 + math.atan2(
        math.sin(bearing) * math.sin(delta) * math.cos(lat1),
        math.cos(delta) - math.sin(lat1) * math.sin(lat2),
    )

    # Convert back to degrees
    lat2_deg = math.degrees(lat2)
    lon2_deg = math.degrees(lon2)

    # Normalize longitude to [-180, 180)
    lon2_deg = (lon2_deg + 540) % 360 - 180

    return lat2_deg, lon2_deg


def get_optimal_direction(bearing_direction, wind_direction):
    optimal_direction = None
    bearing_direction_sv = bearing_direction
    wind_direction_sv = wind_direction
    if (bearing_direction >= 270 and wind_direction <= 90) or (wind_direction >= 270 and bearing_direction <= 90):
        if bearing_direction >= 270:
            bearing_direction = 360 - bearing_direction
        if wind_direction >= 270:
            wind_direction = 360 - wind_direction

        optimal_direction = (bearing_direction + wind_direction) / 2 + max(bearing_direction_sv, wind_direction_sv)
        if optimal_direction >= 360:
            optimal_direction = optimal_direction - 360
        return optimal_direction

    optimal_direction = (abs(bearing_direction - wind_direction)) / 2 + min(bearing_direction_sv, wind_direction_sv)
    return optimal_direction


def haversine_m(lat1, lon1, lat2, lon2):
    R = 6371.0  # km
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return int((R * c) * 1000)  # in meters


def adjust_course(from_coordinate, to_coordinate, wind_direction):
    bearing_direction = bearing_from_coords(
        from_coordinate[0], from_coordinate[1], to_coordinate[0], to_coordinate[1]
    )
    optimal_direction = get_optimal_direction(bearing_direction, wind_direction)
    if optimal_direction >= ROUTING_DIRECTION_THRESHOLD:
        optimal_direction_min = optimal_direction-ROUTING_DIRECTION_THRESHOLD
        optimal_direction_max = optimal_direction+ROUTING_DIRECTION_THRESHOLD
    else:
        optimal_direction_min = optimal_direction
        optimal_direction_max = optimal_direction+ROUTING_DIRECTION_THRESHOLD
    #generate a random distance between 1m and routing distance meters
    rng = np.random.default_rng()
    random_distance = rng.integers(low=1, high=ROUTING_DISTANCE, size=1)[0]
    random_direction = rng.uniform(low=optimal_direction_min, high=optimal_direction_max, size=1)[0]
    print(f"Checking random distance: {random_distance}")
    print(f"Checking random direction: {random_direction}")
    lat, long = reverse_harvesine(from_coordinate[0], from_coordinate[1], random_distance, random_direction)
    return lat, long

def wind_direction_check(from_coordinate, to_coordinate, wind_direction):
    bearing_direction = bearing_from_coords(
        from_coordinate[0], from_coordinate[1], to_coordinate[0], to_coordinate[1]
    )
    if wind_direction >= WIND_DIRECTION_THRESHOLD:
        wind_direction_min = wind_direction - WIND_DIRECTION_THRESHOLD
        wind_direction_max = wind_direction + WIND_DIRECTION_THRESHOLD
    else:
        wind_direction_min = wind_direction
        wind_direction_max = wind_direction + WIND_DIRECTION_THRESHOLD

    if wind_direction_min <= bearing_direction <= wind_direction_max:
        return True
    else:
        print(f"NOT POSSIBLE WIND DIRECTION: {wind_direction}")
        return False


def elevation_check(to_coordinate):
    next_elevation = get_elevation(to_coordinate[0], to_coordinate[1])
    if next_elevation < ELEVATION:
        return True
    else:
        print(f"NOT POSSIBLE ELEVATION: {next_elevation}")
        return False


def relative_humidity_check(relative_humidity):
    if relative_humidity <= 90:
        return True
    else:
        print(f"NOT POSSIBLE HUMIDITY: {relative_humidity}")
        return False


def precipitation_check(precipitation):
    if precipitation > 0:
        print(f"NOT POSSIBLE PRECIPITATION: {precipitation}")
        return False
    else:
        return True


def temperature_check(temperature):
    if 10 < temperature < 25:
        return True
    else:
        print(f"NOT POSSIBLE TEMPERATURE: {temperature}")
        return False

def evaluate_weather(weather, from_coordinate, to_coordinate):
    temperature_2m = weather.Variables(0).Value()
    relative_humidity_2m = weather.Variables(1).Value()
    dew_point_2m = weather.Variables(2).Value()
    apparent_temperature = weather.Variables(3).Value()
    precipitation_probability = weather.Variables(4).Value()
    precipitation = weather.Variables(5).Value()
    rain = weather.Variables(6).Value()
    showers = weather.Variables(7).Value()
    snowfall = weather.Variables(8).Value()
    snow_depth = weather.Variables(9).Value()
    code = weather.Variables(10).Value()
    pressure_msl = weather.Variables(11).Value()
    surface_pressure = weather.Variables(12).Value()
    cloud_cover = weather.Variables(13).Value()
    cloud_cover_low = weather.Variables(14).Value()
    cloud_cover_mid = weather.Variables(15).Value()
    cloud_cover_high = weather.Variables(16).Value()
    visibility = weather.Variables(17).Value()
    evapotranspiration = weather.Variables(18).Value()
    et0_fao_evapotranspiration = weather.Variables(19).Value()
    vapour_pressure_deficit = weather.Variables(20).Value()
    wind_speed_10m = weather.Variables(21).Value()
    wind_speed_80m = weather.Variables(22).Value()
    wind_speed_120m = weather.Variables(23).Value()
    wind_speed_180m = weather.Variables(24).Value()
    wind_direction_10m = weather.Variables(25).Value()
    wind_direction_80m = weather.Variables(26).Value()
    wind_direction_120m = weather.Variables(27).Value()
    wind_direction_180m = weather.Variables(28).Value()
    wind_gusts_10m = weather.Variables(29).Value()
    temperature_80m = weather.Variables(30).Value()
    temperature_120m = weather.Variables(31).Value()
    temperature_180m = weather.Variables(32).Value()

    if not temperature_check(temperature_80m):
        lat, long = adjust_course(from_coordinate, to_coordinate, wind_direction_80m)
        return lat, long

    if not precipitation_check(precipitation):
        lat, long = adjust_course(from_coordinate, to_coordinate, wind_direction_80m)
        return lat, long

    if not relative_humidity_check(relative_humidity_2m):
        lat, long = adjust_course(from_coordinate, to_coordinate, wind_direction_80m)
        return lat, long

    if not elevation_check(to_coordinate):
        if not HANDLE_ELEVATION:
            lat, long = adjust_course(from_coordinate, to_coordinate, wind_direction_80m)
            return lat, long
        else:
            if not REALTIME_ROUTING:
                print("NOT REALTIME ROUTING")
                print("Increasing routing elevation...")
                global ELEVATION
                ELEVATION += 50
                return to_coordinate

    if not wind_direction_check(from_coordinate, to_coordinate, wind_direction_80m):
        lat, long = adjust_course(from_coordinate, to_coordinate, wind_direction_80m)
        return lat, long

    print("NO WEATHER/ELEVATION ISSUE")
    return to_coordinate

def compute_distance_matrix(locations):
    """Creates callback to return distance between points."""
    distances = {}
    for from_counter, from_coordinate in enumerate(locations):
        distances[from_counter] = {}
        for to_counter, to_coordinate in enumerate(locations):
            if from_counter == to_counter:
                distances[from_counter][to_counter] = 0
            else:
                # Euclidean distance
                distances[from_counter][to_counter] = haversine_m(
                    from_coordinate[0], from_coordinate[1], to_coordinate[0], to_coordinate[1]
                )
    return distances


def get_routes(solution, routing, manager, locations):
    """Get vehicle routes from a solution and store them in an array."""
    # Get vehicle routes and store them in a two-dimensional array whose
    # i,j entry is the jth location visited by vehicle i along its route.
    routes = []
    for route_nbr in range(routing.vehicles()):
        index = routing.Start(route_nbr)
        route = [locations[manager.IndexToNode(index)]]
        while not routing.IsEnd(index):
            index = solution.Value(routing.NextVar(index))
            route.append(locations[manager.IndexToNode(index)])
        routes.append(route)
    return routes


def print_solution(manager, routing, solution, locations):
    """Prints solution on console."""
    print(f"Objective: {solution.ObjectiveValue()}")
    index = routing.Start(0)
    plan_output = "Route:\n"
    route_distance = 0
    while not routing.IsEnd(index):
        plan_output += f" ~{locations[manager.IndexToNode(index)]}~ ->"
        previous_index = index
        index = solution.Value(routing.NextVar(index))
        route_distance += routing.GetArcCostForVehicle(previous_index, index, 0)
    plan_output += f" ~{locations[manager.IndexToNode(index)]}~ \n"
    plan_output += f"Objective: {route_distance}m\n"
    print(plan_output)
    return route_distance


def tsp(locations):
    global ROUTING_DISTANCE
    # Create the routing index manager.
    manager = pywrapcp.RoutingIndexManager(
        len(locations), 1, 0
    )

    # Create Routing Model.
    routing = pywrapcp.RoutingModel(manager)

    distance_matrix = compute_distance_matrix(locations)

    def distance_callback(from_index, to_index):
        """Returns the distance between the two nodes."""
        # Convert from routing variable Index to distance matrix NodeIndex.
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return distance_matrix[from_node][to_node]

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)

    # Define cost of each arc.
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    # Setting first solution heuristic.
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )

    # Solve the problem.
    solution = routing.SolveWithParameters(search_parameters)

    # Print solution on console.
    if solution:
        ROUTING_DISTANCE = print_solution(manager, routing, solution, locations)
        return get_routes(solution, routing, manager, locations)[0]
    else:
        return None

def initiate_map(coordinates):
    lat_sum = 0
    lon_sum = 0
    for coords in coordinates:
        lat_sum += coords[0]
        lon_sum += coords[1]

    avg_lat = lat_sum / len(coordinates)
    avg_lon = lon_sum / len(coordinates)

    m = folium.Map(location=[avg_lat, avg_lon], zoom_start=16)

    return m

def print_routing_map(m, coordinate, color, text):
    folium.Marker(
        location=[coordinate[0], coordinate[1]],
        popup=text,
        icon=folium.Icon(color=color, icon='info-sign')
    ).add_to(m)

    m.save("map.html")

locations_original = LOCATIONS.copy()
locations_after_tsp = tsp(locations_original)

m = initiate_map(locations_after_tsp)

for idx, coordinate in enumerate(locations_after_tsp):
    print_routing_map(m, coordinate, "blue", f"Main Stops: {idx+1}")

route = []
stops = 0

for idx in range(len(locations_after_tsp) - 1):
    print(f"Checking between {locations_after_tsp[idx]} and {locations_after_tsp[idx + 1]}")
    new_coordinates = calculate_coordinates(
        locations_after_tsp[idx],
        locations_after_tsp[idx + 1],
    )
    for idx2 in range(len(new_coordinates)):
        # ignore first and last (must visits)
        if idx2 == 0 or idx2 == len(new_coordinates) - 1:
            continue
        print(f"Checking Intermediates,  from {new_coordinates[idx2-1]} to {new_coordinates[idx2]}")
        ROUTING_DISTANCE = haversine_m(
            new_coordinates[idx2-1][0], new_coordinates[idx2-1][1], new_coordinates[idx2][0], new_coordinates[idx2][1]
        )
        weather = get_weather(new_coordinates[idx2])
        lat, long = evaluate_weather(weather, new_coordinates[idx2-1], new_coordinates[idx2])
        tries = 1
        while not ((lat, long) == new_coordinates[idx2]):
            if tries == 10:
                print("Tried 10 times...Increasing threshold")
                ROUTING_DIRECTION_THRESHOLD += 1
                tries = 0
            print(f"Checking new: {(lat, long)}")
            new_coordinates[idx2] = (lat, long)
            print_routing_map(m, new_coordinates[idx2], "green", "Checking...")
            weather = get_weather(new_coordinates[idx2])
            lat, long = evaluate_weather(weather, new_coordinates[idx2 - 1], new_coordinates[idx2])
            tries += 1
        if new_coordinates[idx2] not in route:
            stops += 1
            route.append(new_coordinates[idx2])
            print_routing_map(m, new_coordinates[idx2], "red", f"Intermediate: {stops}")

# print(locations_after_check)
# locations_after_check = list(set(locations_after_check))
# print(locations_after_check)
# print_routing_map(locations_after_check)