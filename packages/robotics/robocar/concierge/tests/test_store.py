import stat

import pytest
from conftest import START

from teuvo_concierge.domain import TERMINAL, Actor, State
from teuvo_concierge.store import DAY, Payment, Refused, Store

EVIDENCE = Payment("cs_x", True, "a@example.com", None)


def test_only_evidence_makes_an_order_paid(desk):
    order = desk.quoted()
    for actor in Actor:
        assert not desk.store.move(order["id"], State.PAID, actor, START)
    for actor in (Actor.PAYER, Actor.RUN, Actor.TIMER):
        assert not desk.store.record_payment(order["id"], actor, EVIDENCE, START)
    assert desk.order()["state"] == State.QUOTED
    assert desk.store.record_payment(order["id"], Actor.WEBHOOK, EVIDENCE, START)


def test_state_payment_and_consent_are_not_plain_fields(desk):
    order = desk.quoted()
    for name in ("state", "paid_at", "consent_at", "text", "fee_eur"):
        with pytest.raises(ValueError, match="not settable"):
            desk.store.set_fields(order["id"], **{name: 1})


def test_a_second_payment_record_changes_nothing(desk):
    order = desk.paid()
    other = Payment("cs_other", False, "other@example.com", None)
    assert not desk.store.record_payment(order["id"], Actor.WEBHOOK, other, START)
    assert dict(desk.order()) == dict(order)


@pytest.mark.parametrize("exit_state", sorted(TERMINAL))
def test_no_actor_moves_an_order_out_of_an_exit(desk, exit_state):
    order = desk.quoted()
    desk.store.db.execute("UPDATE orders SET state = ?", (exit_state,))
    for target in State:
        for actor in Actor:
            assert not desk.store.move(order["id"], target, actor, START)
    assert not desk.store.record_payment(order["id"], Actor.LAURI, EVIDENCE, START)


def test_dispatch_needs_payment_consent_and_the_confirmation(desk):
    order = desk.quoted()

    def blocker():
        return desk.store.dispatch_blocker(order["id"], START, 4)

    assert "not PAID" in blocker()
    desk.mailer.down = True
    desk.rail.pay(order, consent=False)
    desk.say(f"paid {order['code']}")
    assert "consent" in blocker()
    desk.store.db.execute("UPDATE orders SET consent_at = 1")
    assert "confirmation" in blocker()
    assert not desk.store.take_lease(order["id"], START, 4)
    desk.store.set_fields(order["id"], confirmation_sent_at=START)
    assert blocker() is None
    desk.store.set_fields(order["id"], dispatch_hold=1)
    assert "Lauri" in blocker()


def test_one_run_at_a_time_and_a_repeat_is_a_no_op(desk):
    first, second = desk.paid("r1"), desk.paid("r2")
    assert desk.store.take_lease(first["id"], START, 4)
    assert not desk.store.take_lease(first["id"], START, 4)
    assert not desk.store.take_lease(second["id"], START, 4)
    desk.store.release_lease(second["id"])  # not its lease
    assert desk.store.lease()["code"] == first["code"]
    desk.store.release_lease(first["id"])
    assert desk.store.take_lease(second["id"], START, 4)


def test_planning_runs_are_capped_per_calendar_month(desk):
    order = desk.paid()
    assert desk.store.take_lease(order["id"], START, 1)
    desk.store.release_lease(order["id"])
    assert not desk.store.take_lease(order["id"], START, 1)
    assert desk.store.take_lease(order["id"], START + 31 * DAY, 1)


@pytest.mark.parametrize("line", ["cancel", "refunded"])
def test_an_exit_during_a_run_asks_for_the_run_to_stop(desk, line):
    order = desk.paid()
    desk.store.take_lease(order["id"], START, 4)
    desk.store.move(order["id"], State.APPROVED, Actor.RUN, START)
    assert not desk.store.run_must_stop()
    desk.say(f"{line} {order['code']}")
    assert desk.store.run_must_stop()
    # Whatever the run then reports, the order stays out.
    for target in (State.PLANNING, State.PLAN_READY, State.PAID, State.FAILED):
        assert not desk.store.move(order["id"], target, Actor.RUN, START)


def test_an_edit_makes_the_old_version_unapprovable(desk):
    desk.ask()
    desk.store.edit_request(1, "A soft gripper", START)
    with pytest.raises(Refused, match="version 2"):
        desk.store.approve_request(1, 1, 40, START)
    assert desk.store.approve_request(1, 2, 40, START)["text"] == "A soft gripper"
    with pytest.raises(Refused, match="already approved"):
        desk.store.edit_request(1, "Something else", START)


def test_the_database_and_its_backup_are_owner_only(desk, tmp_path):
    desk.quoted()
    copy = tmp_path / "copy.db"
    desk.store.backup(copy)
    for path in (tmp_path / "concierge.db", copy):
        assert stat.S_IMODE(path.stat().st_mode) == 0o600
    restored = Store(copy)
    assert restored.order(1)["code"] == desk.order()["code"]
    restored.close()


def test_a_failed_step_rolls_the_whole_move_back(desk):
    order = desk.quoted()
    with pytest.raises(RuntimeError), desk.store.tx():
        desk.store.move(order["id"], State.AWAITING_PAYMENT, Actor.PAYER, START)
        raise RuntimeError
    assert desk.order()["state"] == State.QUOTED


def test_two_connections_cannot_both_move_an_order(desk, tmp_path):
    order = desk.quoted()
    other = Store(tmp_path / "concierge.db")
    assert other.move(order["id"], State.WITHDRAWN, Actor.LAURI, START)
    assert not desk.store.record_payment(order["id"], Actor.WEBHOOK, EVIDENCE, START)
    other.close()
