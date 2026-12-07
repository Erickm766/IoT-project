"""ETL: extrae eventos crudos de MongoDB (Staging), los limpia y los carga en PostgreSQL."""
import os
from datetime import datetime

import psycopg
from dotenv import load_dotenv
from pymongo import MongoClient

TIPOS_VALIDOS = {"normal", "vibracion", "golpe", "caida_libre", "inclinacion"}
ACCEL_LIMITE_G = 16.0
GYRO_LIMITE_DPS = 550.0

PREPARE_SQL = """
ALTER TABLE eventos_dispositivo
ADD COLUMN IF NOT EXISTS mongo_id VARCHAR(24);

CREATE UNIQUE INDEX IF NOT EXISTS idx_eventos_mongo_id
ON eventos_dispositivo(mongo_id);
"""

INSERT_SQL = """
INSERT INTO eventos_dispositivo (
    mongo_id,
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
    %s, %s, %s, %s, %s, %s,
    %s, %s, %s, %s, %s,
    %s, %s, %s
)
ON CONFLICT (mongo_id) DO NOTHING;
"""


def limpiar_timestamp(doc, origen):
    """Convierte timestamp ISO a datetime; en eventos reales sin hora usa _recibido.fecha."""
    ts = doc.get("timestamp")
    if isinstance(ts, datetime):
        return ts, False
    if isinstance(ts, str) and ts.strip():
        try:
            return datetime.fromisoformat(ts.strip().replace("Z", "+00:00")), False
        except ValueError:
            pass
    if origen == "real":
        recibido = doc.get("_recibido")
        if isinstance(recibido, dict) and isinstance(recibido.get("fecha"), datetime):
            return recibido["fecha"], True
    return None, False


def limpiar_ejes(bloque, limite):
    """Extrae x, y, z validando tipo numérico y rango físico; anula valores imposibles."""
    if not isinstance(bloque, dict):
        return (None, None, None), 1
    corregidos = 0
    valores = []
    for eje in ("x", "y", "z"):
        val = bloque.get(eje)
        if isinstance(val, (int, float)) and not isinstance(val, bool) and abs(val) <= limite:
            valores.append(float(val))
        else:
            if val is not None:
                corregidos += 1
            valores.append(None)
    return tuple(valores), corregidos


def transform(doc):
    """Limpia y normaliza un documento de MongoDB. Devuelve (tupla_sql, corregidos) o (None, 0) si se descarta."""
    if not isinstance(doc, dict) or "mensaje_invalido" in doc:
        return None, 0

    device_id = doc.get("device_id")
    if not isinstance(device_id, str) or not device_id.strip():
        return None, 0
    device_id = device_id.strip()

    raw_origen = doc.get("origen")
    origen = raw_origen.strip().lower() if isinstance(raw_origen, str) and raw_origen.strip() else "desconocido"

    raw_ruta = doc.get("ruta")
    if not isinstance(raw_ruta, str) or not raw_ruta.strip():
        return None, 0
    ruta = raw_ruta.strip()

    raw_tipo = doc.get("tipo_evento")
    if not isinstance(raw_tipo, str):
        return None, 0
    tipo_evento = raw_tipo.strip().lower()
    if tipo_evento not in TIPOS_VALIDOS:
        return None, 0
    corregidos = 1 if raw_tipo != tipo_evento else 0

    timestamp, ts_corregido = limpiar_timestamp(doc, origen)
    if timestamp is None:
        return None, 0
    if ts_corregido:
        corregidos += 1

    (ax, ay, az), err_a = limpiar_ejes(doc.get("accel_g"), ACCEL_LIMITE_G)
    (gx, gy, gz), err_g = limpiar_ejes(doc.get("gyro_dps"), GYRO_LIMITE_DPS)
    corregidos += err_a + err_g

    vibracion_esperada = 1 if tipo_evento == "vibracion" else 0
    if doc.get("vibracion") != vibracion_esperada:
        corregidos += 1
    vibracion = vibracion_esperada

    inclinacion_esperada = 1 if tipo_evento == "inclinacion" else 0
    if doc.get("inclinacion") != inclinacion_esperada:
        corregidos += 1
    inclinacion = inclinacion_esperada

    mongo_id = str(doc["_id"]) if "_id" in doc else None

    return (
        mongo_id,
        device_id,
        ruta,
        timestamp,
        origen,
        tipo_evento,
        ax, ay, az,
        gx, gy, gz,
        vibracion,
        inclinacion,
    ), corregidos


def run_etl(batch_size=1000):
    load_dotenv()

    mongo_client = MongoClient(os.getenv("MONGO_URI"), serverSelectionTimeoutMS=10000)
    mongo_db = mongo_client[os.getenv("MONGO_DATABASE")]
    mongo_collection = mongo_db[os.getenv("MONGO_COLLECTION")]

    mongo_client.admin.command("ping")
    print(f"Conectado a MongoDB ({mongo_db.name}.{mongo_collection.name}) | Documentos: {mongo_collection.count_documents({})}")

    pg_conn = psycopg.connect(
        host=os.getenv("POSTGRES_HOST"),
        port=os.getenv("POSTGRES_PORT"),
        dbname=os.getenv("POSTGRES_DATABASE"),
        user=os.getenv("POSTGRES_USER"),
        password=os.getenv("POSTGRES_PASSWORD"),
    )

    leidos = validos = descartados = corregidos_total = 0
    batch = []
    mongo_cursor = mongo_collection.find().batch_size(batch_size)

    try:
        with pg_conn.cursor() as cursor:
            cursor.execute(PREPARE_SQL)
            pg_conn.commit()
            antes = cursor.execute("SELECT COUNT(*) FROM eventos_dispositivo").fetchone()[0]

            for doc in mongo_cursor:
                leidos += 1
                fila, corregidos = transform(doc)
                if fila is None:
                    descartados += 1
                    continue
                validos += 1
                corregidos_total += corregidos
                batch.append(fila)

                if len(batch) >= batch_size:
                    cursor.executemany(INSERT_SQL, batch)
                    pg_conn.commit()
                    batch.clear()

            if batch:
                cursor.executemany(INSERT_SQL, batch)
                pg_conn.commit()

            despues = cursor.execute("SELECT COUNT(*) FROM eventos_dispositivo").fetchone()[0]
            insertados = despues - antes
            duplicados = validos - insertados

        print(
            f"ETL listo | Leídos: {leidos} | Insertados: {insertados} | "
            f"Duplicados omitidos: {duplicados} | Descartados: {descartados} | "
            f"Campos corregidos: {corregidos_total}"
        )
    except Exception as error:
        pg_conn.rollback()
        print(f"Error en ETL: {error}")
        raise
    finally:
        mongo_cursor.close()
        pg_conn.close()
        mongo_client.close()


if __name__ == "__main__":
    run_etl()
