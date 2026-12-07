"""Legacy (pre-collection-run) databases upgrade in place without data loss."""
import sqlite3
from pathlib import Path

from wifi_logger_visualizer.database_manager import DatabaseManager

LEGACY_SCHEMA = """
CREATE TABLE IF NOT EXISTS maps (
    id INTEGER PRIMARY KEY,
    content_hash TEXT NOT NULL UNIQUE,
    captured_at TEXT NOT NULL,
    source_yaml_path TEXT NOT NULL,
    yaml_text TEXT NOT NULL,
    image_name TEXT NOT NULL,
    image_data BLOB NOT NULL,
    resolution REAL NOT NULL,
    origin_x REAL NOT NULL,
    origin_y REAL NOT NULL,
    origin_yaw REAL NOT NULL,
    width INTEGER NOT NULL,
    height INTEGER NOT NULL,
    negate INTEGER NOT NULL,
    occupied_thresh REAL NOT NULL,
    free_thresh REAL NOT NULL
);

CREATE TABLE IF NOT EXISTS wifi_cells (
    map_id INTEGER NOT NULL REFERENCES maps(id),
    cell_x INTEGER NOT NULL,
    cell_y INTEGER NOT NULL,
    center_x REAL NOT NULL,
    center_y REAL NOT NULL,
    visit_id TEXT NOT NULL,
    first_observed_at TEXT NOT NULL,
    last_observed_at TEXT NOT NULL,
    sample_count INTEGER NOT NULL,
    connected INTEGER NOT NULL,
    interface TEXT,
    ssid TEXT,
    bssid TEXT,
    frequency_mhz REAL,
    signal_dbm_min REAL,
    signal_dbm_max REAL,
    signal_dbm_last REAL,
    tx_bitrate_mbps_min REAL,
    tx_bitrate_mbps_max REAL,
    tx_bitrate_mbps_last REAL,
    rx_bitrate_mbps_min REAL,
    rx_bitrate_mbps_max REAL,
    rx_bitrate_mbps_last REAL,
    tx_retries_min REAL,
    tx_retries_max REAL,
    tx_retries_last REAL,
    tx_failed_min REAL,
    tx_failed_max REAL,
    tx_failed_last REAL,
    PRIMARY KEY (map_id, cell_x, cell_y)
);

CREATE TABLE IF NOT EXISTS wifi_surveys (
    map_id INTEGER NOT NULL REFERENCES maps(id),
    cell_x INTEGER NOT NULL,
    cell_y INTEGER NOT NULL,
    measured_at TEXT NOT NULL,
    target_host TEXT NOT NULL,
    target_address TEXT,
    bssid TEXT,
    upload_mbps REAL,
    download_mbps REAL,
    idle_latency_ms REAL,
    idle_jitter_ms REAL,
    idle_packet_loss_percent REAL,
    loaded_latency_ms REAL,
    loaded_jitter_ms REAL,
    loaded_packet_loss_percent REAL,
    success INTEGER NOT NULL,
    error_text TEXT,
    PRIMARY KEY (map_id, cell_x, cell_y, target_host)
);

CREATE INDEX IF NOT EXISTS wifi_cells_map_time
    ON wifi_cells(map_id, last_observed_at);
CREATE INDEX IF NOT EXISTS wifi_surveys_map_time
    ON wifi_surveys(map_id, measured_at);
"""


def make_legacy_db(path: Path) -> None:
    conn = sqlite3.connect(path)
    conn.executescript(LEGACY_SCHEMA)
    for map_id in (2, 5):
        conn.execute(
            "INSERT INTO maps VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (map_id, f"hash{map_id}", f"2026-10-0{map_id}T00:00:00+00:00", "/m.yaml",
             "image: m.pgm", "m.pgm", b"P5 1 1 255\n\x00", 0.05, 0, 0, 0, 1, 1, 0, .65, .25),
        )
        conn.execute(
            "INSERT INTO wifi_cells (map_id,cell_x,cell_y,center_x,center_y,visit_id,first_observed_at,"
            "last_observed_at,sample_count,connected,ssid,signal_dbm_last)"
            " VALUES (?,1,2,0.5,0.5,'v1','t0','t1',3,1,'home',-55)", (map_id,)
        )
    conn.execute("INSERT INTO wifi_surveys (map_id,cell_x,cell_y,measured_at,target_host,download_mbps,success)"
                 " VALUES (5,1,2,'t1','router',87.5,1)")
    conn.commit()
    conn.close()


def test_legacy_database_is_migrated_without_data_loss(tmp_path):
    path = tmp_path / "wifi.db"
    make_legacy_db(path)

    database = DatabaseManager(str(path))
    maps = database.list_maps()
    assert [(m["id"], m["run_id"], m["revision"], m["temporary"]) for m in maps] == [
        (5, 0, 1, 0), (2, 0, 1, 0)]
    assert database.get_run(0)["map_source"] == "saved"
    cells = database.get_cells(5)
    assert len(cells) == 1 and cells[0]["signal_dbm_last"] == -55 and cells[0]["latitude"] is None
    assert len(database.get_surveys(5)) == 1
    assert database.conn.execute("PRAGMA foreign_key_check").fetchall() == []
    assert database.conn.execute("PRAGMA foreign_keys").fetchone()[0] == 1
    # New runs and maps continue normally after the migration.
    run_id = database.start_run()
    assert run_id >= 1
    database.close()

    assert Path(f"{path}.pre-runs-migration.bak").exists()
    # Reopening is a no-op.
    database = DatabaseManager(str(path))
    assert len(database.list_maps()) == 2
    database.close()


def test_temporary_cleanup_never_touches_migrated_maps(tmp_path):
    path = tmp_path / "wifi.db"
    make_legacy_db(path)
    database = DatabaseManager(str(path))
    database.start_run(map_source="live")
    database.start_run(map_source="live")  # deletes the previous temporary run
    assert {m["id"] for m in database.list_maps()} == {2, 5}
    assert len(database.get_cells(2)) == 1
    database.close()
