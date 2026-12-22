from pathlib import Path

import pytest

from teuvo_concierge.cli import main
from teuvo_concierge.config import ConfigError, load_fees, page_config, service_config

EXAMPLE_FEES = Path(__file__).parent.parent / "fees.example.toml"
SELLER = {
    "TEUVO_SELLER_NAME": "Myyjä",
    "TEUVO_SELLER_ADDRESS": "Katu 1",
    "TEUVO_SELLER_EMAIL": "m@example.com",
    "TEUVO_SELLER_PHONE": "0",
}
ENV = SELLER | {
    "TEUVO_PAGE_URL": "https://teuvo.example/",
    "TEUVO_FEES_FILE": str(EXAMPLE_FEES),
    "TEUVO_MQTT_URL": "mqtts://concierge:p%40ss@broker.example",
    "TEUVO_SMTP_URL": "smtp://u:p@mail.example",
    "TEUVO_MAIL_FROM": "teuvo@example.com",
    "TEUVO_STRIPE_KEY": "rk_test_abc",
    "TEUVO_TELEGRAM_TOKEN": "1:abc",
    "TEUVO_TELEGRAM_USER_ID": "1001",
}


def test_the_environment_is_read_and_secrets_stay_out_of_the_repr():
    config = service_config(ENV)
    assert (config.mqtt.port, config.mqtt.password) == (8883, "p@ss")
    assert (config.smtp.port, config.livemode) == (587, False)
    assert config.page_url == "https://teuvo.example"
    for secret in ("p@ss", "rk_test_abc", "1:abc"):
        assert secret not in repr(config)


@pytest.mark.parametrize(
    "change",
    [
        {"TEUVO_STRIPE_KEY": "sk_test_abc"},
        {"TEUVO_STRIPE_KEY": "rk_live_abc"},
        {"TEUVO_PAGE_URL": "http://teuvo.example"},
        {"TEUVO_MQTT_URL": "http://broker"},
        {"TEUVO_TELEGRAM_USER_ID": "@lauri"},
        {"TEUVO_PAYMENT_METHODS": "card,klarna"},
        {"TEUVO_REQUESTS_PER_DAY": "0"},
        {"TEUVO_SELLER_NAME": " "},
        {"TEUVO_FEES_FILE": "/nonexistent"},
    ],
)
def test_a_setting_that_breaks_a_rule_is_refused(change):
    with pytest.raises(ConfigError):
        service_config(ENV | change)


def test_a_live_key_needs_the_reviewed_texts():
    live = ENV | {"TEUVO_STRIPE_KEY": "rk_live_x", "TEUVO_TERMS_REVIEWED": "1"}
    assert service_config(live).livemode


def test_a_bad_url_is_reported_without_its_password():
    env = ENV | {"TEUVO_MQTT_URL": "mqtt://u:hunter2@broker:port"}
    with pytest.raises(ConfigError) as caught:
        service_config(env)
    assert "hunter2" not in str(caught.value)


def test_the_page_refuses_to_hold_the_services_keys():
    env = SELLER | {"TEUVO_STRIPE_WEBHOOK_SECRET": "whsec_x"}
    assert page_config(env).webhook_secret == "whsec_x"
    with pytest.raises(ConfigError, match="does not belong"):
        page_config(env | {"TEUVO_STRIPE_KEY": "rk_test_x"})


@pytest.mark.parametrize("line", ["motion = 0", 'motion = "40"', "motion = true", ""])
def test_a_fee_table_must_price_every_category(tmp_path, line):
    text = EXAMPLE_FEES.read_text().replace("motion = 40", line)
    path = tmp_path / "fees.toml"
    path.write_text(text)
    with pytest.raises(ConfigError):
        load_fees(path)


def test_ctl_works_on_the_host_without_any_credential(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("TEUVO_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("TEUVO_FEES_FILE", str(EXAMPLE_FEES))
    assert main(["ctl", "list"]) == 0
    assert "Nothing open" in capsys.readouterr().out
    assert main(["backup", str(tmp_path / "copy.db")]) == 0
    assert (tmp_path / "copy.db").stat().st_size > 0
