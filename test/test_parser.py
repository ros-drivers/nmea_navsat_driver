import math

from libnmea_navsat_driver import parser

SECONDS_OF_DAY = 12 * 3600 + 35 * 60 + 19  # 12:35:19


def test_convert_time_rmc_without_fractional_seconds():
    """A 6-digit RMC time (no fractional seconds) must not raise (issue #135)."""
    secs, nanosecs = parser.convert_time_rmc('161226', '123519')
    assert secs % 86400 == SECONDS_OF_DAY
    assert nanosecs == 0


def test_convert_time_rmc_with_fractional_seconds():
    secs, nanosecs = parser.convert_time_rmc('161226', '123519.25')
    assert secs == parser.convert_time_rmc('161226', '123519')[0]
    assert nanosecs == 250000000


def test_convert_time_rmc_with_trailing_dot():
    assert parser.convert_time_rmc('161226', '123519.')[1] == 0


def test_convert_time_rmc_empty_time():
    secs, nanosecs = parser.convert_time_rmc('161226', '')
    assert math.isnan(secs) and math.isnan(nanosecs)


def test_convert_time_without_fractional_seconds():
    secs, nanosecs = parser.convert_time('123519')
    assert secs % 86400 == SECONDS_OF_DAY
    assert nanosecs == 0


def test_parse_rmc_sentence_without_fractional_seconds():
    sentence = '$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,161226,003.1,W*65'
    data = parser.parse_nmea_sentence(sentence)['RMC']
    assert data['fix_valid']
    assert data['utc_time'][0] % 86400 == SECONDS_OF_DAY
    assert data['utc_time'][1] == 0
    assert math.isclose(data['latitude'], 48 + 7.038 / 60)
    assert math.isclose(data['longitude'], 11 + 31.0 / 60)


def test_parse_gga_sentence():
    sentence = '$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47'
    data = parser.parse_nmea_sentence(sentence)['GGA']
    assert data['fix_type'] == 1
    assert data['num_satellites'] == 8
    assert math.isclose(data['altitude'], 545.4)
