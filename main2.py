import openmeteo_requests
import pandas as pd
import requests_cache
from retry_requests import retry
import requests
import random
import math

LOCATIONS = [
    (6.827165940029939, 80.6737829437264),
    (6.830345682428665, 80.66613403800328),
    (6.83121392503047, 80.6784070250955),
    (6.83419393032808, 80.66288562664948),
    (6.8297949134706935, 80.65991174493278)
]
ELEVATION = 1690 + 50

def get_elevation(latitude, longitude):
    response = requests.get(f"https://api.open-meteo.com/v1/elevation?latitude={latitude}&longitude={longitude}")
    return response.json()["elevation"][0]

def get_weather(latitudes, longitudes, elevations):
    # Setup the Open-Meteo API client with cache and retry on error
    cache_session = requests_cache.CachedSession('.cache', expire_after=3600)
    retry_session = retry(cache_session, retries=5, backoff_factor=0.2)
    openmeteo = openmeteo_requests.Client(session=retry_session)

    # Make sure all required weather variables are listed here
    # The order of variables in hourly or daily is important to assign them correctly below
    url = "https://api.open-meteo.com/v1/forecast"
    params = {
        "latitude": latitudes,
        "longitude": longitudes,
        "current": ["temperature_2m", "relative_humidity_2m", "dew_point_2m", "apparent_temperature",
                    "precipitation_probability", "precipitation", "rain", "showers", "snowfall", "snow_depth",
                    "weather_code", "pressure_msl", "surface_pressure", "cloud_cover", "cloud_cover_low",
                    "cloud_cover_mid", "cloud_cover_high", "visibility", "evapotranspiration",
                    "et0_fao_evapotranspiration", "vapour_pressure_deficit", "wind_speed_10m", "wind_speed_80m",
                    "wind_speed_120m", "wind_speed_180m", "wind_direction_10m", "wind_direction_80m",
                    "wind_direction_120m", "wind_direction_180m", "wind_gusts_10m", "temperature_80m",
                    "temperature_120m", "temperature_180m"],
        "elevation": elevations,
        "timezone": "Asia/Colombo"
    }
    responses = openmeteo.weather_api(url, params=params)

    # Process 3 locations
    for response in responses:
        print(f"\nCoordinates: {response.Latitude()}°N {response.Longitude()}°E")
        print(f"Elevation: {response.Elevation()} m asl")
        print(f"Timezone difference to GMT+0: {response.UtcOffsetSeconds()}s")

        # Process current data. The order of variables needs to be the same as requested.
        current = response.Current()
        temperature_2m = current.Variables(0).Value()
        relative_humidity_2m = current.Variables(1).Value()
        dew_point_2m = current.Variables(2).Value()
        apparent_temperature = current.Variables(3).Value()
        precipitation_probability = current.Variables(4).Value()
        precipitation = current.Variables(5).Value()
        rain = current.Variables(6).Value()
        showers = current.Variables(7).Value()
        snowfall = current.Variables(8).Value()
        snow_depth = current.Variables(9).Value()
        code = current.Variables(10).Value()
        pressure_msl = current.Variables(11).Value()
        surface_pressure = current.Variables(12).Value()
        cloud_cover = current.Variables(13).Value()
        cloud_cover_low = current.Variables(14).Value()
        cloud_cover_mid = current.Variables(15).Value()
        cloud_cover_high = current.Variables(16).Value()
        visibility = current.Variables(17).Value()
        evapotranspiration = current.Variables(18).Value()
        et0_fao_evapotranspiration = current.Variables(19).Value()
        vapour_pressure_deficit = current.Variables(20).Value()
        wind_speed_10m = current.Variables(21).Value()
        wind_speed_80m = current.Variables(22).Value()
        wind_speed_120m = current.Variables(23).Value()
        wind_speed_180m = current.Variables(24).Value()
        wind_direction_10m = current.Variables(25).Value()
        wind_direction_80m = current.Variables(26).Value()
        wind_direction_120m = current.Variables(27).Value()
        wind_direction_180m = current.Variables(28).Value()
        wind_gusts_10m = current.Variables(29).Value()
        temperature_80m = current.Variables(30).Value()
        temperature_120m = current.Variables(31).Value()
        temperature_180m = current.Variables(32).Value()

def random_location_around(lat, lng, radius_m):
    """
    Generate a uniformly distributed random point within a circle
    of radius_m meters around (lat, lng).
    """
    # Earth's radius in meters
    R = 6_371_000

    # Convert radius from meters to radians
    radius_rad = radius_m / R

    # Random angle (bearing) in radians
    angle = random.uniform(0, 2 * math.pi)

    # Random distance — sqrt ensures UNIFORM distribution within the circle
    # (without sqrt, points cluster near the center)
    distance = radius_rad * math.sqrt(random.uniform(0, 1))

    lat1 = math.radians(lat)
    lng1 = math.radians(lng)

    # Spherical offset calculation
    new_lat = math.asin(
        math.sin(lat1) * math.cos(distance) +
        math.cos(lat1) * math.sin(distance) * math.cos(angle)
    )
    new_lng = lng1 + math.atan2(
        math.sin(angle) * math.sin(distance) * math.cos(lat1),
        math.cos(distance) - math.sin(lat1) * math.sin(new_lat)
    )

    return math.degrees(new_lat), math.degrees(new_lng)

def generate_new_location_with_low_elevation(base_location):
    radius = 1
    tries = 1
    new_lat, new_long = random_location_around(base_location[0], base_location[1], radius)
    elevation = get_elevation(new_lat, new_long)
    while elevation > ELEVATION:
        tries += 1
        new_lat, new_long = random_location_around(base_location[0], base_location[1], radius)
        elevation = get_elevation(new_lat, new_long)
        if tries == 10:
            radius += 1
            tries = 0
    return new_lat, new_long

def get_elevations_for_locations(locations):
    locations_with_elevations = []
    for location in locations:
        elevation = get_elevation(location[0], location[1])
        if elevation > ELEVATION:
            location = generate_new_location_with_low_elevation(location)
        locations_with_elevations.append((location, elevation))
    return locations_with_elevations



