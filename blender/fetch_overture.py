"""Download building outlines (Google/Microsoft/OSM via Overture Maps) for the whole campus (map_campus.osm area).
Run once from TUAH_Project/blender with internet:  pip install duckdb && python3 fetch_overture.py
Writes overture_buildings.geojson, which build_campus.py reads."""
import duckdb, time, json
t=time.time()
con=duckdb.connect()
con.execute("INSTALL httpfs; LOAD httpfs; INSTALL spatial; LOAD spatial; SET s3_region='us-west-2';")
rows=con.execute("""
 SELECT id, names.primary, height, num_floors, class, sources[1].dataset, ST_AsGeoJSON(geometry)
 FROM read_parquet('s3://overturemaps-us-west-2/release/2026-11-18.0/theme=buildings/type=building/*', hive_partitioning=1)
 WHERE bbox.xmin BETWEEN 103.423 AND 103.440 AND bbox.ymin BETWEEN 3.526 AND 3.553
""").fetchall()
F=[{'type':'Feature','properties':dict(id=r[0],name=r[1],height=r[2],num_floors=r[3],cls=r[4],src=r[5]),'geometry':json.loads(r[6])} for r in rows]
json.dump({'type':'FeatureCollection','features':F},open('overture_buildings.geojson','w'))
print(len(F),'buildings in', round(time.time()-t), 's')
