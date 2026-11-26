"""Entry-boundary tests only; not physics or task acceptance."""
import pytest
from simulation_validation import contact_force_diagnostic as diagnostic


def test_requires_kernel_isolation(monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX', raising=False)
    with pytest.raises(RuntimeError, match='kernel isolation'):
        diagnostic.main()


@pytest.mark.parametrize('arguments', [[], ['qualify'], ['seal']])
def test_cannot_run_or_seal_gate_qualification(monkeypatch, arguments):
    monkeypatch.setenv('INTEGRATED_SANDBOX', '1')
    monkeypatch.setattr('sys.argv', ['contact_force_diagnostic']+arguments)
    with pytest.raises(ValueError, match='one diagnostic only'):
        diagnostic.main()
