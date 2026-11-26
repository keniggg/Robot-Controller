"""Explicit isolated opt-in and compiled-header binding; no grasp claim."""
import json
from pathlib import Path
import pytest
from .actuation_response_candidate import derive, validate_scope, REPLACEMENTS
from .inprocess_transport import InProcessTransport
from .virtual_feedback import VirtualFeedback
from .test_virtual_feedback import encoder_parameters
from .evidence import reference


@pytest.mark.parametrize('enabled,phase,execute,clock', [
    (True,False,True,'physics'),(True,True,False,'physics'),
    (True,True,True,'wall'),(1,True,True,'physics'),('yes',True,True,'physics')])
def test_candidate_cannot_enter_ordinary_or_ambiguous_execution(enabled,phase,execute,clock):
    with pytest.raises(ValueError):
        validate_scope(enabled,qualified_phase=phase,virtual_execution=execute,task_clock=clock)


def test_default_remains_original_and_explicit_phase_is_valid():
    validate_scope(False,qualified_phase=False,virtual_execution=False,task_clock='wall')
    validate_scope(True,qualified_phase=True,virtual_execution=True,task_clock='physics')


@pytest.mark.parametrize('candidate',[False,True])
def test_actual_feedback_compilation_binds_explicit_header_without_editing_original(tmp_path,candidate):
    header=Path('src/real-arm/alicia_d_driver/include/alicia_d_driver/actuation_confirmation.hpp')
    before=reference(header)
    bus=InProcessTransport(encoder_parameters(),1_000_000_000).install()
    output=tmp_path/'driver';output.mkdir()
    try:
        driver=VirtualFeedback(bus,encoder_parameters(),output,'mock-header-only','0'*64,
                               actuation_response_candidate=candidate)
        driver.close()
        record=json.loads((output/'virtual_feedback_contract.json').read_bytes())
        assert record['actuation_response_candidate'] is candidate
        if candidate:
            derived=output/'actuation_response_candidate/actuation_confirmation.hpp'
            restored=derived.read_bytes()
            for before_text, after_text in reversed(REPLACEMENTS):
                restored=restored.replace(after_text.encode(),before_text.encode())
            assert restored==header.read_bytes()
            assert '-I'+str(derived.parent) in record['compile_command']
            assert record['actuation_header_derivation']==reference(derived.with_name('derivation.json'))
        else:
            assert record['actuation_header_derivation'] is None
            assert not (output/'actuation_response_candidate').exists()
        assert reference(header)==before
    finally:bus.close()


def test_source_change_cannot_be_silently_rebased(tmp_path):
    changed=tmp_path/'changed.hpp';changed.write_text('changed source')
    with pytest.raises(ValueError,match='original actuation probe source differs'):
        derive(changed,tmp_path/'out')
