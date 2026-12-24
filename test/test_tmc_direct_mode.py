from __future__ import annotations

from types import SimpleNamespace

import pytest
from tmc_setup import DRIVERS, make_current_helper, make_fields


@pytest.mark.parametrize("driver", sorted(DRIVERS))
def test_the_hold_current_is_the_run_current_in_direct_mode(driver):
    fields, driver_has = make_fields(driver), {}
    helper = make_current_helper(
        driver,
        SimpleNamespace(
            get_fields=lambda: fields,
            set_register=lambda name, value, time: driver_has.update(
                {name: value}
            ),
        ),
    )

    def written():
        value = driver_has["IHOLD_IRUN"]
        return fields.get_field("ihold", value), fields.get_field("irun", value)

    def bits(run, hold):
        _, irun, ihold = helper._calc_current(run, hold)
        assert ihold < irun
        return ihold, irun

    hold, run = bits(0.9, 0.5)
    helper.set_direct_mode(True)
    assert written() == (run, run)
    helper.set_direct_mode(False)
    assert written() == (hold, run)
    # and with a new current set in between
    helper.set_direct_mode(True)
    helper.set_current(0.7, 0.4, 1.0)
    hold, run = bits(0.7, 0.4)
    assert written() == (run, run)
    helper.set_direct_mode(False)
    assert written() == (hold, run)
