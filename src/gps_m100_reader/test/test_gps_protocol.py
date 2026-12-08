import math
import pytest

from gps_m100_reader.gps_protocol import parse_line

LINE = 'Lat: -7.765400 Lon: 110.372100 Alt: 150.2m Spd: 0.5km/h Head: 21.5° Sats: 9'


def test_legacy_coordinates_do_not_silently_become_a_valid_fix():
    packet = parse_line(LINE)
    assert packet.latitude == -7.7654 and packet.longitude == 110.3721
    assert not packet.valid_fix and packet.reason == 'legacy_fix_validity_unknown'
    trusted = parse_line(LINE, trust_legacy_fix=True)
    assert trusted.valid_fix and trusted.validity_source == 'operator_trusted_legacy'


def test_esp32_log_omits_unit_suffixes_on_altitude_and_speed():
    line = 'Lat: -7.765400 Lon: 110.372100 Alt: 150.2 Spd: 0.5 Head: 21 Sats: 9'
    packet = parse_line(line)
    assert packet.latitude == -7.7654 and packet.longitude == 110.3721
    assert packet.reason == 'legacy_fix_validity_unknown'
    assert parse_line(line + ' Fix: 1 Age_ms: 100').valid_fix


def test_receiver_fix_and_age_override_legacy_trust():
    assert parse_line(LINE+' Fix: 1 Age_ms: 100').valid_fix
    assert not parse_line(LINE+' Fix: 0', trust_legacy_fix=True).valid_fix
    assert not parse_line(LINE+' Fix: true Age_ms: 5000', trust_legacy_fix=True).valid_fix


@pytest.mark.parametrize('line', [LINE.replace('Sats: 9','Sats: 0'),
    LINE.replace('-7.765400','-97.1'), LINE.replace('110.372100','190'),
    LINE.replace('-7.765400','N/A')])
def test_invalid_receiver_values_are_not_valid_even_when_legacy_is_trusted(line):
    assert not parse_line(line, trust_legacy_fix=True).valid_fix


@pytest.mark.parametrize('suffix', [' Fix: nan', ' Fix: 10', ' Age_ms: -1', ' ignored',
                                   ' Fix: 1 Fix: 0', ' Age_ms: 1 Age_ms: 5000'])
def test_malformed_validity_suffix_is_not_ignored(suffix):
    assert parse_line(LINE+suffix, trust_legacy_fix=True) is None


def test_unknown_altitude_and_course_do_not_erase_horizontal_fix():
    packet = parse_line(LINE.replace('150.2','N/A').replace('21.5','N/A')+' Fix: true')
    assert packet.valid_fix
    assert math.isnan(packet.altitude_raw) and math.isnan(packet.heading_deg)


def test_nmea_and_startup_text_are_not_misparsed_as_esp32_positions():
    assert parse_line('Initializing GPS...') is None
    assert parse_line('$GNGGA,12345') is None
