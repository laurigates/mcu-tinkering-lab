"""Finnish texts for the payer: Stripe, e-mail and the terms.

DRAFTS. PRD-014 needs them reviewed before Phase 1, and the service refuses a
live Stripe key until TEUVO_TERMS_REVIEWED=1 says they were.
"""

from __future__ import annotations

import sqlite3
from dataclasses import dataclass
from datetime import datetime

from .facts import HELSINKI

#: MobilePay becomes "Vipps" in Finland on 12.1.2027. Changed only here.
WALLET_NAME = "MobilePay"


@dataclass(frozen=True)
class Seller:
    """KSL 6:9: who sells, and how to reach them."""

    name: str
    address: str
    email: str
    phone: str


def product_name(code: str) -> str:
    return f"Teuvon päivityksen suunnittelutyö, tilaus {code}"


def early_start_request(page_url: str) -> str:
    """KSL 6:15: the express request and the acknowledgement. Stripe's limit
    for this text is 1,200 characters."""
    return (
        "Pyydän, että suunnittelu aloitetaan ennen 14 päivän peruuttamisajan"
        " päättymistä. Ymmärrän, että jos peruutan aloittamisen jälkeen, maksan"
        " tehdystä työstä kohtuullisen korvauksen, ja että peruuttamisoikeus"
        f" päättyy, kun suunnitelma on toimitettu. Ehdot: {page_url}/ehdot"
    )


def invoice_footer(order_url: str) -> str:
    return f"Tilauksen sivu ja peruuttaminen: {order_url}"


def terms(seller: Seller) -> list[tuple[str, str]]:
    """The pre-contract information, as (heading, paragraph)."""
    return [
        (
            "Myyjä",
            f"{seller.name}, {seller.address}. {seller.email}, {seller.phone}.",
        ),
        (
            "Mitä ostat",
            "Suunnittelutyön: kirjallisen suunnitelman siitä, miten toivomasi"
            " ominaisuus lisättäisiin Teuvoon, osaluettelon ja kustannusarvion."
            " Rakentaminen ja osat eivät kuulu hintaan. Maksu ei ole lahjoitus.",
        ),
        (
            "Hinta",
            "Tilauksen sivulla näkyvä hinta on kokonaishinta. Myyjä ei ole"
            " arvonlisäverovelvollinen.",
        ),
        (
            "Maksaminen",
            "Stripen maksusivulla kortilla tai, jos se on tarjolla,"
            f" {WALLET_NAME}-sovelluksella.",
        ),
        (
            "Toimitus",
            "Suunnitelma julkaistaan tilauksen sivulla. Hyväksytty toive ja"
            " suunnitelma ovat julkisia GitHubissa. Nimeäsi tai yhteystietojasi"
            " ei julkaista.",
        ),
        (
            "Peruuttaminen",
            "Voit peruuttaa tilauksen 14 päivän kuluessa sen tekemisestä syytä"
            " ilmoittamatta. Peruuta tilauksen omalla sivulla tai lähetä"
            f" ilmoitus osoitteeseen {seller.email}. Jos pyysit aloittamaan"
            " työn peruuttamisajan kuluessa, maksat ennen peruutusta tehdystä"
            " työstä kohtuullisen korvauksen. Oikeus päättyy, kun suunnitelma"
            " on pyynnöstäsi toimitettu kokonaan. Muu osa maksusta palautetaan"
            " 14 päivän kuluessa samalla maksutavalla.",
        ),
        (
            "Virheet ja riidat",
            "Ota ensin yhteyttä myyjään. Jos asia ei ratkea, voit saattaa sen"
            " kuluttajariitalautakunnan ratkaistavaksi (kuluttajariita.fi)."
            " Sitä ennen ota yhteyttä kuluttajaneuvontaan"
            " (kuluttajaneuvonta.fi).",
        ),
    ]


def _when(at: int) -> str:
    return f"{datetime.fromtimestamp(at, HELSINKI):%-d.%-m.%Y klo %-H.%M}"


def confirmation_mail(
    order: sqlite3.Row, seller: Seller, page_url: str
) -> tuple[str, str]:
    """KSL 6:13: the contract on a durable medium, sent before planning starts."""
    order_url = f"{page_url}/o/{order['token']}"
    info = "\n\n".join(f"{head}\n{body}" for head, body in terms(seller))
    return (
        f"Tilausvahvistus {order['code']}",
        f"""Kiitos tilauksesta {order["code"]}.

Tilaus: {order["text"]}
Hinta: {order["fee_eur"]} euroa
Maksu vahvistettu: {_when(order["paid_at"])}

Hyväksyit maksaessasi tämän pyynnön:
{early_start_request(page_url)}

Tilauksen sivu, lasku ja peruuttaminen:
{order_url}
Säilytä linkki: se on henkilökohtainen.

{info}
""",
    )


def link_mail(order: sqlite3.Row, page_url: str) -> tuple[str, str]:
    return (
        f"Tilauksen {order['code']} sivu",
        f"""Pyysit linkkiä tilauksen {order["code"]} sivulle:
{page_url}/o/{order["token"]}

Jos et pyytänyt sitä, voit jättää viestin huomiotta.
""",
    )


def withdrawal_mail(
    order: sqlite3.Row, name: str, at: int, *, settled: bool
) -> tuple[str, str]:
    """KSL 6:14 a: the receipt, with the statement's content and time."""
    outcome = (
        "Tilaus on peruutettu. Lauri palauttaa maksun ja kertoo, jos siitä"
        " vähennetään jo tehdyn työn osuus."
        if settled
        else "Työtä on jo toimitettu, joten Lauri tarkistaa peruutuksen ja vastaa sinulle."
    )
    return (
        f"Peruutusilmoitus vastaanotettu, tilaus {order['code']}",
        f"""Peruutusilmoituksesi on vastaanotettu {_when(at)}.

Ilmoitus: Peruutan tilauksen {order["code"]} ({order["text"]}).
Ilmoittaja: {name}

{outcome}
""",
    )
