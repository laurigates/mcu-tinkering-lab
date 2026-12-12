"""Where the bridge's broker URL comes from (issue #1353).

MQTT_URL wins when set. Otherwise the URL is built from the ROBOCAR_MQTT_*
values `just glitchtip::bridge` reads through tools/with-secrets.sh (the
environment, else fnox), so the broker credentials are not copied into .env.
"""

from robocar_glitchtip_bridge.main import mqtt_auth, mqtt_url


def test_an_explicit_mqtt_url_wins():
    env = {
        "MQTT_URL": "mqtt://a:b@broker:1884",
        "ROBOCAR_MQTT_URI": "mqtt://other:1883",
        "ROBOCAR_MQTT_USER": "robocar",
        "ROBOCAR_MQTT_PASSWORD": "pw",
    }
    assert mqtt_url(env) == "mqtt://a:b@broker:1884"


def test_built_from_the_robot_broker_and_credentials():
    env = {
        "ROBOCAR_MQTT_URI": "mqtt://192.168.0.106:11883",
        "ROBOCAR_MQTT_USER": "robocar",
        "ROBOCAR_MQTT_PASSWORD": "pw",
    }
    assert mqtt_url(env) == "mqtt://robocar:pw@192.168.0.106:11883"


def test_credentials_are_quoted_into_the_url():
    env = {
        "ROBOCAR_MQTT_URI": "mqtt://broker:1883",
        "ROBOCAR_MQTT_USER": "robo car",
        "ROBOCAR_MQTT_PASSWORD": "p@ss:w/rd",
    }
    assert mqtt_url(env) == "mqtt://robo%20car:p%40ss%3Aw%2Frd@broker:1883"


def test_a_broker_without_credentials_stays_anonymous():
    assert mqtt_url({"ROBOCAR_MQTT_URI": "mqtt://broker:1883"}) == "mqtt://broker:1883"


def test_an_empty_mqtt_url_falls_through():
    env = {"MQTT_URL": "", "ROBOCAR_MQTT_URI": "mqtt://broker"}
    assert mqtt_url(env) == "mqtt://broker"


def test_the_default_is_the_local_broker():
    assert mqtt_url({}) == "mqtt://localhost:1883"


def test_quoted_credentials_come_back_whole():
    env = {
        "ROBOCAR_MQTT_URI": "mqtt://broker:1883",
        "ROBOCAR_MQTT_USER": "robo car",
        "ROBOCAR_MQTT_PASSWORD": "p@ss:w/rd",
    }
    assert mqtt_auth(mqtt_url(env)) == ("robo car", "p@ss:w/rd")


def test_an_anonymous_url_has_no_auth():
    assert mqtt_auth("mqtt://broker:1883") == (None, None)
