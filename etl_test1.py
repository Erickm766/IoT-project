
import os
from datetime import datetime

from pymongo import MongoClient
import psycopg
from dotenv import load_dotenv

load_dotenv()

# MongoDB
mongo_client = MongoClient(
    os.getenv("MONGO_URI"),
    serverSelectionTimeoutMS=10000
)

mongo_db = mongo_client[os.getenv("MONGO_DATABASE")]
mongo_collection = mongo_db[os.getenv("MONGO_COLLECTION")]

mongo_client.admin.command("ping")
print("Connected to AWS MongoDB!")

# PostgreSQL
pg_conn = psycopg.connect(
    host=os.getenv("POSTGRES_HOST"),
    port=os.getenv("POSTGRES_PORT"),
    dbname=os.getenv("POSTGRES_DATABASE"),
    user=os.getenv("POSTGRES_USER"),
    password=os.getenv("POSTGRES_PASSWORD")
)


def transform(doc):

    timestamp = doc.get("timestamp")

    if isinstance(timestamp, str):
        timestamp = datetime.fromisoformat(
            timestamp.replace("Z", "+00:00")
        )

    accel = doc.get("accel_g") or {}
    gyro = doc.get("gyro_dps") or {}

    return (
        doc.get("device_id"),
        doc.get("ruta"),
        timestamp,
        doc.get("origen"),
        doc.get("tipo_evento"),

        accel.get("x"),
        accel.get("y"),
        accel.get("z"),

        gyro.get("x"),
        gyro.get("y"),
        gyro.get("z"),

        doc.get("vibracion"),
        doc.get("inclinacion")
    )


INSERT_SQL = """
INSERT INTO eventos_dispositivo (
    device_id,
    ruta,
    timestamp,
    origen,
    tipo_evento,
    accel_x,
    accel_y,
    accel_z,
    gyro_x,
    gyro_y,
    gyro_z,
    vibracion,
    inclinacion
)
VALUES (
    %s, %s, %s, %s, %s,
    %s, %s, %s, %s, %s,
    %s, %s, %s
);
"""
print("MongoDB database:", mongo_db.name)
print("MongoDB collection:", mongo_collection.name)

print(
    "Documents in MongoDB:",
    mongo_collection.count_documents({})
)

print(
    "Sample document:",
    mongo_collection.find_one()
)

def run_etl(batch_size=1000):

    total = 0
    batch = []

    mongo_cursor = mongo_collection.find().batch_size(batch_size)

    try:
        with pg_conn.cursor() as cursor:

            for doc in mongo_cursor:

                try:
                    batch.append(transform(doc))

                except (ValueError, TypeError, KeyError) as error:
                    print(f"Error processing document: {error}")
                    continue

                if len(batch) >= batch_size:

                    cursor.executemany(INSERT_SQL, batch)
                    pg_conn.commit()

                    total += len(batch)
                    print(f"Transferred: {total}")

                    batch.clear()

            if batch:
                cursor.executemany(INSERT_SQL, batch)
                pg_conn.commit()

                total += len(batch)

        print(f"ETL completed: {total} records transferred.")

    except Exception as error:
        pg_conn.rollback()
        print(f"ETL failed: {error}")
        raise

    finally:
        mongo_cursor.close()


if __name__ == "__main__":

    try:
        run_etl()

    finally:
        pg_conn.close()
        mongo_client.close()
