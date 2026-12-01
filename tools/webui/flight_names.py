"""@file flight_names.py
@brief Имена записей на плате и локальных копий с датой скачивания по часам ПК.
"""
import re

BOARD_FLIGHT = re.compile(r'[0-9]{3}_[0-9]{4}_[0-9]{4}')
DOWNLOAD_STAMP = r'[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}'
LOCAL_FLIGHT = re.compile(rf'(?:{DOWNLOAD_STAMP}__{BOARD_FLIGHT.pattern}(?:-[0-9]+)?|{BOARD_FLIGHT.pattern})')
