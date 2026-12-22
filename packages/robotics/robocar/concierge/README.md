# Teuvo concierge

The server half of Teuvo's upgrade desk
([PRD-014](../../../../docs/requirements/PRD-014-teuvo-sponsored-upgrades.md),
FR-025 to FR-027 and FR-030). It takes upgrade requests from the robots, asks
Lauri about each one, sells the plan through a Stripe Payment Link, and tells
the robots what they may say about an order.

It is built for Phase 0: a Stripe sandbox, no real money. It has not run against
Stripe, Telegram or a robot yet.

## Parts

| Process | Does | Holds |
|---|---|---|
| `teuvo-concierge run` | Orders, broker, phone gate, Payment Links, mail | The restricted Stripe key, broker, Telegram and mail credentials, `concierge.db` |
| `teuvo-concierge page` | The public order page, forms and webhook receiver | The webhook signing secret only |

They share two owner-only files. The service writes `projection.json` for the
page, and the page puts what it receives in `inbox.db` for the service.

| Module | Holds |
|---|---|
| `domain.py` | States, the table of who may move an order where, request validation |
| `store.py` | SQLite: every change, the evidence rule for `PAID`, the planning lease, the job queue |
| `service.py` | What each event does |
| `facts.py` | The facts document and its Finnish ETA phrases |
| `payments.py` | Payment Links, and the checks on a paid session |
| `commands.py`, `telegram.py` | The phone gate; `ctl` runs the same commands on the host |
| `texts.py` | Finnish texts for the payer. **Drafts, not legally reviewed** |

## Rules the code holds

- An unpaid order becomes `PAID` only on Lauri's *mark paid* or a signed
  webhook, and for both only after the service has fetched the Checkout Session
  itself and its status, mode, order, amount and currency match.
- Planning needs `consent_at` and `confirmation_sent_at`. The dispatch itself
  comes with `teuvo-plan.yml` (#855); `Store.take_lease` is its gate.
- Nothing leaves `EXPIRED`, `WITHDRAWN`, `REFUNDED` or `DONE`.
- Only text Lauri approved, in the version he read, enters an order.
- A live Stripe key is refused until `TEUVO_TERMS_REVIEWED=1` is set.

## Phone gate

Telegram, through one adapter (`telegram.py`, the `Channel` protocol). Request
texts pass through Telegram's servers; payer names, e-mails and order links do
not. Home Assistant is the alternative if that is not acceptable.

Reply to a request to change its text. The other actions are buttons or typed
lines; `help` lists them. With no Telegram token set, use `ctl`:

```sh
just robocar-concierge::ctl list
just robocar-concierge::ctl approve 12 1
```

## Set up the sandbox

1. **Stripe.** `stripe sandbox create`, then in that sandbox:
   - a restricted key with write on Products, Prices and Payment Links, and read
     on Checkout Sessions and Invoices;
   - `<page URL>/ehdot` as the terms-of-service URL under Public details, which
     `consent_collection` needs;
   - a webhook endpoint at `<page URL>/stripe/webhook` for
     `checkout.session.completed`, `checkout.session.async_payment_succeeded`
     and `checkout.session.async_payment_failed`.
2. **Telegram.** Create a bot with @BotFather, send it `/start`, and find your
   numeric user id.
3. **Broker.** A `concierge` user that may write `teuvo/+/upgrade/facts` and
   `teuvo/concierge/status`, and read `teuvo/+/upgrade/request` and
   `teuvo/+/status`.
4. **Tunnel.** A Cloudflare Tunnel whose public hostname points at
   `http://localhost:8080`, with its token in `tunnel.env` as `TUNNEL_TOKEN=…`.
5. **Settings.** Copy `service.env.example`, `page.env.example` and
   `fees.example.toml` to the names without `.example`, fill them in, and start:

```sh
just robocar-concierge::up
just robocar-concierge::request "A small gripper" motion   # stands in for the robot
```

## Backup

`concierge.db` holds the orders and the facts `seq`. PRD-014 wants the backup
encrypted, and a restore tested before Phase 1:

```sh
docker compose exec service teuvo-concierge backup /data/copy.db
docker compose exec service cat /data/copy.db | age -r "$AGE_RECIPIENT" > concierge.db.age
docker compose exec service rm /data/copy.db
```

## Develop

```sh
just robocar-concierge::check   # ty and pytest
```

The MQTT session tests need `mosquitto` on `PATH` and are skipped without it.
CI installs it.
