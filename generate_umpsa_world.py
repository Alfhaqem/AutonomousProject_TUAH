#!/usr/bin/env python3

import sys
import json
import time
from pathlib import Path
from typing import List, Tuple
import requests
import numpy as np
import geopandas as gpd
import ezdxf
from shapely.geometry import Polygon, MultiPolygon, LineString, MultiLineString, box
from shapely.ops import unary_union
import pyproj
import trimesh
from pygltflib import GLTF2, Material, PbrMetallicRoughness

BBOX = {
    'min_lon': 103.4180,
    'min_lat': 3.5350,
    'max_lon': 103.4390,
    'max_lat': 3.5530
}

UTM_CRS = "EPSG:32648"
WGS84_CRS = "EPSG:4326"

CAMPUS_BOUNDARY_WGS84 = Polygon([
    (103.4180, 3.5350),
    (103.4390, 3.5350),
    (103.4390, 3.5530),
    (103.4180, 3.5530),
])

OUTPUT_DIR = Path(__file__).parent
MODELS_DIR = OUTPUT_DIR / "models" / "umpsa_pekan"
MESHES_DIR = MODELS_DIR / "meshes"
WORLDS_DIR = OUTPUT_DIR / "worlds"

MATERIALS = {
    'building': (0.85, 0.85, 0.80, 1.0),
    'road': (0.15, 0.15, 0.15, 1.0),
    'water': (0.2, 0.4, 0.7, 1.0),
    'ground': (0.4, 0.5, 0.4, 1.0),
}


def fetch_overture_buildings() -> gpd.GeoDataFrame:
    print("Fetching Overture Maps buildings...")

    try:
        import duckdb

        query = f"""
        INSTALL spatial;
        LOAD spatial;
        INSTALL httpfs;
        LOAD httpfs;

        SELECT
            id,
            geometry,
            height,
            num_floors
        FROM read_parquet('s3://overturemaps-us-west-2/release/2024-11-13.0/theme=buildings/type=building/*',
                          filename=true, hive_partitioning=1)
        WHERE bbox.xmin >= {BBOX['min_lon']}
          AND bbox.xmax <= {BBOX['max_lon']}
          AND bbox.ymin >= {BBOX['min_lat']}
          AND bbox.ymax <= {BBOX['max_lat']};
        """

        con = duckdb.connect()
        result = con.execute(query).fetchdf()

        if len(result) == 0:
            print("No buildings found in Overture Maps, using fallback...")
            return create_fallback_buildings()

        gdf = gpd.GeoDataFrame(result, geometry=gpd.GeoSeries.from_wkb(result['geometry']))
        gdf.crs = WGS84_CRS

        print(f"Fetched {len(gdf)} buildings from Overture Maps")
        return gdf

    except Exception as e:
        print(f"Overture Maps fetch failed: {e}")
        print("Using fallback buildings...")
        return create_fallback_buildings()


def create_fallback_buildings() -> gpd.GeoDataFrame:
    print("Creating fallback buildings...")

    buildings = []

    building_coords = [
        [(103.425, 3.545), (103.426, 3.545), (103.426, 3.546), (103.425, 3.546)],
        [(103.427, 3.544), (103.428, 3.544), (103.428, 3.545), (103.427, 3.545)],
        [(103.424, 3.543), (103.425, 3.543), (103.425, 3.544), (103.424, 3.544)],
        [(103.426, 3.542), (103.427, 3.542), (103.427, 3.543), (103.426, 3.543)],
        [(103.428, 3.542), (103.429, 3.542), (103.429, 3.543), (103.428, 3.543)],
    ]

    for coords in building_coords:
        poly = Polygon(coords)
        buildings.append({
            'geometry': poly,
            'height': 9.0,
            'num_floors': 3
        })

    gdf = gpd.GeoDataFrame(buildings, crs=WGS84_CRS)
    print(f"Created {len(gdf)} fallback buildings")
    return gdf


def fetch_osm_roads() -> gpd.GeoDataFrame:
    print("Fetching OSM roads...")

    overpass_url = "https://overpass-api.de/api/interpreter"
    query = f"""
    [out:json][timeout:60];
    (
      way["highway"]({BBOX['min_lat']},{BBOX['min_lon']},{BBOX['max_lat']},{BBOX['max_lon']});
    );
    out geom;
    """

    max_retries = 3
    for attempt in range(max_retries):
        try:
            response = requests.post(overpass_url, data={'data': query}, timeout=60)
            response.raise_for_status()
            data = response.json()

            roads = []
            for element in data.get('elements', []):
                if element['type'] == 'way' and 'geometry' in element:
                    coords = [(node['lon'], node['lat']) for node in element['geometry']]
                    if len(coords) >= 2:
                        line = LineString(coords)
                        highway_type = element.get('tags', {}).get('highway', 'unclassified')
                        roads.append({
                            'geometry': line,
                            'highway': highway_type
                        })

            if roads:
                gdf = gpd.GeoDataFrame(roads, crs=WGS84_CRS)
                print(f"Fetched {len(gdf)} roads from OSM")
                return gdf
            else:
                print("No roads found, using fallback...")
                return create_fallback_roads()

        except Exception as e:
            print(f"OSM fetch attempt {attempt + 1} failed: {e}")
            if attempt < max_retries - 1:
                time.sleep(2)

    return create_fallback_roads()


def create_fallback_roads() -> gpd.GeoDataFrame:
    print("Creating fallback roads...")

    roads = [
        {
            'geometry': LineString([
                (103.420, 3.540), (103.430, 3.540)
            ]),
            'highway': 'primary'
        },
        {
            'geometry': LineString([
                (103.425, 3.538), (103.425, 3.548)
            ]),
            'highway': 'service'
        },
    ]

    gdf = gpd.GeoDataFrame(roads, crs=WGS84_CRS)
    print(f"Created {len(gdf)} fallback roads")
    return gdf


def fetch_osm_water() -> gpd.GeoDataFrame:
    print("Fetching OSM water features...")

    overpass_url = "https://overpass-api.de/api/interpreter"
    query = f"""
    [out:json][timeout:60];
    (
      way["natural"="water"]({BBOX['min_lat']},{BBOX['min_lon']},{BBOX['max_lat']},{BBOX['max_lon']});
      way["waterway"]({BBOX['min_lat']},{BBOX['min_lon']},{BBOX['max_lat']},{BBOX['max_lon']});
    );
    out geom;
    """

    try:
        response = requests.post(overpass_url, data={'data': query}, timeout=60)
        response.raise_for_status()
        data = response.json()

        water_features = []
        for element in data.get('elements', []):
            if element['type'] == 'way' and 'geometry' in element:
                coords = [(node['lon'], node['lat']) for node in element['geometry']]
                if len(coords) >= 3:
                    poly = Polygon(coords)
                    if poly.is_valid:
                        water_features.append({'geometry': poly})

        if water_features:
            gdf = gpd.GeoDataFrame(water_features, crs=WGS84_CRS)
            print(f"Fetched {len(gdf)} water features from OSM")
            return gdf

    except Exception as e:
        print(f"OSM water fetch failed: {e}")

    return gpd.GeoDataFrame(columns=['geometry'], crs=WGS84_CRS)


def reproject_to_utm(gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    return gdf.to_crs(UTM_CRS)


def filter_campus_buildings(buildings: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    print("Filtering buildings within campus boundary...")

    boundary_gdf = gpd.GeoDataFrame([{'geometry': CAMPUS_BOUNDARY_WGS84}], crs=WGS84_CRS)
    boundary_utm = reproject_to_utm(boundary_gdf).geometry.iloc[0]

    buildings_utm = reproject_to_utm(buildings)
    campus_buildings = buildings_utm[buildings_utm.within(boundary_utm)]

    print(f"Filtered to {len(campus_buildings)} campus buildings")
    return campus_buildings


def compute_center_offset(gdf: gpd.GeoDataFrame) -> Tuple[float, float]:
    bounds = gdf.total_bounds
    cx = (bounds[0] + bounds[2]) / 2.0
    cy = (bounds[1] + bounds[3]) / 2.0
    print(f"Center offset: ({cx:.2f}, {cy:.2f}) meters")
    return cx, cy


def apply_offset(gdf: gpd.GeoDataFrame, cx: float, cy: float) -> gpd.GeoDataFrame:
    gdf_copy = gdf.copy()
    gdf_copy.geometry = gdf_copy.geometry.translate(xoff=-cx, yoff=-cy)
    return gdf_copy


def extrude_polygon_to_mesh(poly: Polygon, height: float, color: Tuple[float, float, float, float]) -> trimesh.Trimesh:
    if not poly.is_valid:
        poly = poly.buffer(0)

    if poly.is_empty:
        return None

    coords = np.array(poly.exterior.coords[:-1])
    n_verts = len(coords)

    if n_verts < 3:
        return None

    bottom_verts = np.column_stack([coords, np.zeros(n_verts)])
    top_verts = np.column_stack([coords, np.full(n_verts, height)])

    vertices = np.vstack([bottom_verts, top_verts])

    faces = []

    bottom_face = list(range(n_verts-1, -1, -1))
    faces.append(bottom_face)

    top_face = [i + n_verts for i in range(n_verts)]
    faces.append(top_face)

    for i in range(n_verts):
        next_i = (i + 1) % n_verts
        faces.append([i, next_i, next_i + n_verts])
        faces.append([i, next_i + n_verts, i + n_verts])

    from trimesh.creation import triangulate_polygon
    tri_faces = []
    for face in faces:
        if len(face) == 3:
            tri_faces.append(face)
        else:
            for j in range(1, len(face) - 1):
                tri_faces.append([face[0], face[j], face[j+1]])

    mesh = trimesh.Trimesh(vertices=vertices, faces=tri_faces)
    mesh.visual.vertex_colors = color

    return mesh


def buffer_line_to_polygon(line: LineString, width: float) -> Polygon:
    return line.buffer(width / 2.0, cap_style=2)


def create_ground_plane(bounds, z_offset: float = 0.0) -> trimesh.Trimesh:
    minx, miny, maxx, maxy = bounds
    expand = 0.2
    dx = (maxx - minx) * expand
    dy = (maxy - miny) * expand

    minx -= dx
    maxx += dx
    miny -= dy
    maxy += dy

    vertices = np.array([
        [minx, miny, z_offset],
        [maxx, miny, z_offset],
        [maxx, maxy, z_offset],
        [minx, maxy, z_offset],
    ])

    faces = np.array([
        [0, 1, 2],
        [0, 2, 3],
    ])

    mesh = trimesh.Trimesh(vertices=vertices, faces=faces)
    mesh.visual.vertex_colors = MATERIALS['ground']

    return mesh


def export_mesh_to_glb(mesh: trimesh.Trimesh, filepath: Path):
    mesh.export(str(filepath))
    print(f"Exported: {filepath}")


def export_mesh_to_stl(mesh: trimesh.Trimesh, filepath: Path):
    mesh.export(str(filepath))
    print(f"Exported: {filepath}")


def generate_model_config(model_name: str) -> str:
    return f"""<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <author>
    <name>Auto-generated</name>
    <email>noreply@example.com</email>
  </author>
  <description>UMPSA Pekan Campus 1:1 metric model</description>
</model>
"""


def generate_model_sdf(model_name: str) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{model_name}">
    <static>true</static>

    <link name="terrain">
      <visual name="ground_visual">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/ground.glb</uri></mesh>
        </geometry>
      </visual>
      <collision name="ground_collision">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/ground.stl</uri></mesh>
        </geometry>
      </collision>
    </link>

    <link name="buildings">
      <visual name="buildings_visual">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/buildings.glb</uri></mesh>
        </geometry>
      </visual>
      <collision name="buildings_collision">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/buildings.stl</uri></mesh>
        </geometry>
      </collision>
    </link>

    <link name="roads">
      <visual name="roads_visual">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/roads.glb</uri></mesh>
        </geometry>
      </visual>
      <collision name="roads_collision">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/roads.stl</uri></mesh>
        </geometry>
      </collision>
    </link>

    <link name="water">
      <visual name="water_visual">
        <geometry>
          <mesh><uri>model://umpsa_pekan/meshes/water.glb</uri></mesh>
        </geometry>
      </visual>
    </link>

  </model>
</sdf>
"""


def generate_world_sdf(world_name: str) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <world name="{world_name}">

    <plugin filename="ignition-gazebo-physics-system"
      name="ignition::gazebo::systems::Physics">
      <engine><filename>ignition-physics-dartsim-plugin</filename></engine>
    </plugin>
    <plugin filename="ignition-gazebo-user-commands-system"
      name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system"
      name="ignition::gazebo::systems::SceneBroadcaster"/>

    <gravity>0 0 -9.81</gravity>

    <scene>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.7 0.8 0.9 1</background>
      <sky>
        <clouds>
          <speed>0.1</speed>
        </clouds>
      </sky>
    </scene>

    <light type="directional" name="sun">
      <pose>0 0 100 0 0 0</pose>
      <diffuse>1.0 1.0 1.0 1</diffuse>
      <specular>0.5 0.5 0.5 1</specular>
      <direction>-0.5 -0.5 -1</direction>
      <attenuation>
        <range>1000</range>
      </attenuation>
    </light>

    <include>
      <uri>model://umpsa_pekan</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>

  </world>
</sdf>
"""


def main():
    print("=" * 70)
    print("UMPSA Pekan Campus Gazebo World Generator")
    print("=" * 70)

    MESHES_DIR.mkdir(parents=True, exist_ok=True)
    WORLDS_DIR.mkdir(parents=True, exist_ok=True)

    buildings = fetch_overture_buildings()
    roads = fetch_osm_roads()
    water = fetch_osm_water()

    buildings_utm = reproject_to_utm(buildings)
    roads_utm = reproject_to_utm(roads)
    water_utm = reproject_to_utm(water) if not water.empty else water

    buildings_utm = filter_campus_buildings(buildings)

    cx, cy = compute_center_offset(buildings_utm)

    buildings_centered = apply_offset(buildings_utm, cx, cy)
    roads_centered = apply_offset(roads_utm, cx, cy)
    water_centered = apply_offset(water_utm, cx, cy) if not water_utm.empty else water_utm

    dxf_path = OUTPUT_DIR / "umpsa_compound.dxf"
    doc = ezdxf.new('R2010')
    msp = doc.modelspace()

    for geom in buildings_centered.geometry:
        if isinstance(geom, Polygon):
            points = list(geom.exterior.coords)
            msp.add_lwpolyline(points, close=True)

    doc.saveas(dxf_path)
    print(f"Exported DXF: {dxf_path}")

    print("\nGenerating 3D meshes...")

    building_meshes = []
    for idx, row in buildings_centered.iterrows():
        height = row.get('height', None)
        if height is None:
            num_floors = row.get('num_floors', 3)
            height = num_floors * 3.2 if num_floors else 9.0

        mesh = extrude_polygon_to_mesh(row.geometry, height, MATERIALS['building'])
        if mesh:
            building_meshes.append(mesh)

    if building_meshes:
        buildings_mesh = trimesh.util.concatenate(building_meshes)
        export_mesh_to_glb(buildings_mesh, MESHES_DIR / "buildings.glb")
        export_mesh_to_stl(buildings_mesh, MESHES_DIR / "buildings.stl")

    road_meshes = []
    for idx, row in roads_centered.iterrows():
        highway_type = row.get('highway', 'unclassified')

        if highway_type in ['primary', 'secondary']:
            width = 7.0
        elif highway_type in ['tertiary', 'unclassified', 'service']:
            width = 5.0
        else:
            width = 2.5

        road_poly = buffer_line_to_polygon(row.geometry, width)
        mesh = extrude_polygon_to_mesh(road_poly, 0.05, MATERIALS['road'])
        if mesh:
            road_meshes.append(mesh)

    if road_meshes:
        roads_mesh = trimesh.util.concatenate(road_meshes)
        export_mesh_to_glb(roads_mesh, MESHES_DIR / "roads.glb")
        export_mesh_to_stl(roads_mesh, MESHES_DIR / "roads.stl")

    if not water_centered.empty:
        water_meshes = []
        for idx, row in water_centered.iterrows():
            mesh = extrude_polygon_to_mesh(row.geometry, 0.01, MATERIALS['water'])
            if mesh:
                mesh.apply_translation([0, 0, -0.02])
                water_meshes.append(mesh)

        if water_meshes:
            water_mesh = trimesh.util.concatenate(water_meshes)
            export_mesh_to_glb(water_mesh, MESHES_DIR / "water.glb")
            export_mesh_to_stl(water_mesh, MESHES_DIR / "water.stl")
    else:
        vertices = np.array([[0, 0, -0.02], [0.1, 0, -0.02], [0, 0.1, -0.02]])
        faces = np.array([[0, 1, 2]])
        empty_mesh = trimesh.Trimesh(vertices=vertices, faces=faces)
        empty_mesh.visual.vertex_colors = MATERIALS['water']
        export_mesh_to_glb(empty_mesh, MESHES_DIR / "water.glb")
        export_mesh_to_stl(empty_mesh, MESHES_DIR / "water.stl")

    all_geoms = buildings_centered.geometry.tolist() + roads_centered.geometry.tolist()
    if not water_centered.empty:
        all_geoms += water_centered.geometry.tolist()

    combined = unary_union(all_geoms)
    bounds = combined.bounds

    ground_mesh = create_ground_plane(bounds, z_offset=0.0)
    export_mesh_to_glb(ground_mesh, MESHES_DIR / "ground.glb")
    export_mesh_to_stl(ground_mesh, MESHES_DIR / "ground.stl")

    print("\nGenerating SDF files...")

    model_config_path = MODELS_DIR / "model.config"
    model_config_path.write_text(generate_model_config("umpsa_pekan"))
    print(f"Generated: {model_config_path}")

    model_sdf_path = MODELS_DIR / "model.sdf"
    model_sdf_path.write_text(generate_model_sdf("umpsa_pekan"))
    print(f"Generated: {model_sdf_path}")

    world_sdf_path = WORLDS_DIR / "umpsa_pekan.sdf"
    world_sdf_path.write_text(generate_world_sdf("umpsa_pekan"))
    print(f"Generated: {world_sdf_path}")

    print("\n" + "=" * 70)
    print("VERIFICATION")
    print("=" * 70)

    required_files = [
        MESHES_DIR / "buildings.glb",
        MESHES_DIR / "buildings.stl",
        MESHES_DIR / "roads.glb",
        MESHES_DIR / "roads.stl",
        MESHES_DIR / "water.glb",
        MESHES_DIR / "water.stl",
        MESHES_DIR / "ground.glb",
        MESHES_DIR / "ground.stl",
        MODELS_DIR / "model.config",
        MODELS_DIR / "model.sdf",
        WORLDS_DIR / "umpsa_pekan.sdf",
        OUTPUT_DIR / "umpsa_compound.dxf",
    ]

    all_ok = True
    for filepath in required_files:
        if filepath.exists() and filepath.stat().st_size > 0:
            print(f"✓ {filepath.name} ({filepath.stat().st_size} bytes)")
        else:
            print(f"✗ {filepath.name} MISSING or EMPTY")
            all_ok = False

    print("=" * 70)
    if all_ok:
        print("SUCCESS: All files generated and verified!")
        print(f"\nTo use in Gazebo:")
        print(f"  export IGN_GAZEBO_RESOURCE_PATH=$IGN_GAZEBO_RESOURCE_PATH:{OUTPUT_DIR}")
        print(f"  ign gazebo {WORLDS_DIR / 'umpsa_pekan.sdf'}")
    else:
        print("FAILED: Some files are missing or empty.")
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
