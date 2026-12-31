# -*- coding: utf-8 -*-
import pytest
import json
import os
from donkeycar.parts.web_controller.web import LocalWebController
from donkeycar.config import CENTRAL_CONFIG
from donkeycar.config_migration import load_file


@pytest.fixture
def server():
    cfg = load_file(CENTRAL_CONFIG, os.getcwd())
    server = LocalWebController(cfg.WEB_CONTROL_PORT)
    return server


def test_json_output(server):
    result = server.run()
    json_result = json.dumps(result)
    d = json.loads(json_result)
    
    assert server.port == 8887
    
    assert d is not None
    assert int(d[0]) == 0


def test_web_control_user_defined_port(monkeypatch):
    monkeypatch.setenv('WEB_CONTROL_PORT', "12345")
    cfg = load_file(CENTRAL_CONFIG, os.getcwd())
    server = LocalWebController(port=cfg.WEB_CONTROL_PORT)
    
    assert server.port == 12345

