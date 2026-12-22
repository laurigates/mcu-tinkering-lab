"""Plain-text mail to payers, over SMTP with TLS."""

from __future__ import annotations

import smtplib
import ssl
from email.message import EmailMessage
from email.utils import make_msgid

from .config import Endpoint

_LOOPBACK = ("localhost", "127.0.0.1", "::1")


class Mailer:
    """`smtps://` is TLS from the start, `smtp://` is STARTTLS. Only a mail
    catcher on this host (Mailpit, for the sandbox demo) goes without."""

    def __init__(self, server: Endpoint, sender: str) -> None:
        self._server = server
        self._sender = sender

    def send(self, to: str, subject: str, body: str) -> None:
        message = EmailMessage()
        message["From"] = self._sender
        message["To"] = to
        message["Subject"] = subject
        message["Message-ID"] = make_msgid(domain=self._sender.rpartition("@")[2])
        message.set_content(body)
        server = self._server
        context = ssl.create_default_context()
        if server.tls:
            smtp = smtplib.SMTP_SSL(
                server.host, server.port, timeout=20, context=context
            )
        else:
            smtp = smtplib.SMTP(server.host, server.port, timeout=20)
        with smtp:
            if not server.tls and server.host not in _LOOPBACK:
                smtp.starttls(context=context)
            if server.user:
                smtp.login(server.user, server.password or "")
            smtp.send_message(message)
