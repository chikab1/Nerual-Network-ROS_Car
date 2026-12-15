"""RQT client for the legacy, whitebox and dual-network controllers."""
import json
import time
from . import control_app as legacy


def banner(data):
    version = data.get('version', 'Legacy / untagged')
    phase = data.get('phase', data['state'])
    if phase == 'PREHEAT':
        phase = 'PREHEAT 0.5 s  {}/10'.format(data['preheat_count'])
    return '{}   {}   |   {}'.format(data.get('variant',''),version,phase)


class TrackingPanel(legacy.TrackingPanel):
    def __init__(self, context):
        self.instance = None
        self.connecting = None
        self.retry_at = 0.
        super().__init__(context)
        self.identity = legacy.QLabel('Waiting for version')
        self.identity.setWordWrap(True)
        self.widget.layout().insertWidget(0,self.identity)
        self._disable()

    def _disable(self):
        self.controller_mode.setEnabled(False)
        for control in self.controls:  # STOP is separate, including the Space shortcut.
            control.setEnabled(False)

    def _disconnect(self):
        self._disable()
        self.identity.setText('Disconnected')
        self.instance = self.connecting = None
        self.retry_at = 0.
        if self.client is not None:
            self.client.close()
            self.client = None

    def connect_parameters(self):
        # The base constructor schedules this before the first status message.
        return

    def _request(self, token):
        client = None
        try:
            client = legacy.Client(self.namespace, timeout=3.)
            config = client.get_configuration(timeout=2.)
        except Exception:
            config = None
        if self.closed.is_set():
            if client is not None:
                client.close()
        else:
            self.signals.connected.emit((client,config,token))

    def set_client(self,pair):
        client, config = pair[:2]
        if len(pair)==3:
            if pair[2] is not self.connecting or self.closed.is_set():
                if client is not None:
                    client.close()
                return
            self.connecting = None
            if not config:
                if client is not None:
                    client.close()
                self.retry_at = time.monotonic()+1.
                return
        elif client is not self.client:
            return
        super().set_client((client,config))

    def show_status(self,raw):
        try:
            data = json.loads(raw)
            instance = data.get('instance_id','legacy')
            if instance != self.instance:
                self._disconnect()
                self.instance = instance
                self.result.setText('Refreshing parameters')
            if self.client is None and self.connecting is None and time.monotonic()>=self.retry_at:
                token = self.connecting = object()
                self.background(lambda: self._request(token))
            color = {'A':'#125338','B':'#17428a'}.get(data.get('variant'),'#484848')
            self.identity.setStyleSheet('font:bold 17px; padding:6px; color:white; background:'+color)
            self.identity.setText(banner(data))
            super().show_status(raw)
            text = self.status.text()
            if not data.get('hardware_output'):
                text = text.replace('Motor output enabled','Motor output OFF')
            self.status.setText(text)
            if self.client is None:
                self._disable()
            elif self.result.text()=='Refreshing parameters':
                self.result.setText('Parameters refreshed')
        except (KeyError,ValueError,TypeError,AttributeError):
            self._disconnect()

    def check_connection(self):
        super().check_connection()
        if time.monotonic()-self.last_status_s>1. and self.instance is not None:
            self._disconnect()
