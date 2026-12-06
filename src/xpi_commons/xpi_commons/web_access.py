"""Who may use a web page served by a node: token, browser Origin, bind address.

Shared by the nodes that serve a page (web_joystick, led_web_preview):

* the server listens on loopback unless ``host`` says otherwise;
* every WebSocket needs the token (``?token=``); the page reads it from the URL fragment
  (``#token=``), which the browser never sends to a server or puts in a Referer;
* a browser page from another origin may not connect (cross-site WebSocket hijacking),
  unless listed in ``allowed_origins``.

The Origin is compared with the Host header, which the browser takes from the address it
opened. Against DNS rebinding (an attacker's name that now resolves to the robot) both match,
so there the token is the protection: a rebound page cannot read it from this node's URL.
"""
import hmac
import ipaddress
import os
import secrets
from urllib.parse import urlsplit


def is_loopback(host):
    if host == 'localhost':
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


class WebAccess:
    """Token and Origin checks for one server. ``token`` empty: the environment variable
    ``token_env``, else a random token (logged once by ``log_access_url``)."""

    def __init__(self, host, port, token='', token_env=None, allowed_origins=''):
        self.host, self.port = str(host), int(port)
        token = (os.environ.get(token_env) if token_env else '') or str(token)
        self.token_generated = not token
        self.token = token or secrets.token_urlsafe(16)
        self.allowed_origins = {o.strip().rstrip('/').lower()
                                for o in str(allowed_origins).split(',') if o.strip()}

    def reject_reason(self, headers, token):
        """Why a WebSocket handshake must be refused, or None to accept it.

        headers: the request headers (mapping, lower-case keys); token: the ?token= value.
        """
        # 1. Origin: browsers always send it. Clients that are not browsers send none and
        #    still need the token.
        origin = headers.get('origin')
        if origin is not None and not self.origin_allowed(origin, headers.get('host', '')):
            return f'origin {origin!r} not allowed'
        # 2. Token
        if not hmac.compare_digest(str(token or '').encode(), self.token.encode()):
            return 'missing or wrong token'
        return None

    def origin_allowed(self, origin, host_header):
        origin = origin.strip().rstrip('/').lower()
        if origin in self.allowed_origins:
            return True
        parts = urlsplit(origin)
        # Same origin: the page this node served, opened as http://<host>:<port>/
        return parts.scheme in ('http', 'https') and parts.netloc == host_header.strip().lower()

    def access_url(self, show_token=None):
        url_host = f'[{self.host}]' if ':' in self.host else self.host
        if self.host in ('0.0.0.0', '::'):
            url_host = '<ROBOT_IP>'
        show = self.token_generated if show_token is None else show_token
        return f'http://{url_host}:{self.port}/#token=' + (self.token if show else '<your token>')

    def log_access_url(self, logger, title, risk):
        """Log where to open the page; warn when it is reachable from the network.

        risk: what someone on the network with the token can do ("drive the robot").
        """
        logger.info(f'{title}: open {self.access_url()}')
        if not is_loopback(self.host):
            logger.warn(f'{title} listens on {self.host}: anyone on this network who has the token '
                        f'can {risk}, and plain HTTP is not encrypted. Use only on a trusted network.')
