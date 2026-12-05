"""...........................................................
-- Engineer: Andres Flores
-- Description: function sets up a log file with a timestamped 
-- filename and configures logging to record drone test information.
-- Directory and level come from config.json.
................................................................"""
import logging
import os
from datetime import datetime

from config import get_config


def setup_log_file():
    cfg = get_config()["logging"]
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = cfg["dir"]
    try:
        os.makedirs(log_dir, exist_ok=True)
    except OSError:
        log_dir = os.path.dirname(os.path.abspath(__file__))
    log_filename = os.path.join(log_dir, f"drone_LoRa_log_{timestamp}.log")
    logging.basicConfig(filename=log_filename,
                        level=getattr(logging, cfg["level"]),
                        format='%(asctime)s - %(levelname)s - %(message)s',
                        filemode='w')
    logging.info("Start")
