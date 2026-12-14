"""The motor dashboard: a local web page for driving and testing the MKS boards on the bus (`pixi run dashboard`).

bus (the one thread on the CAN bus) -> bench (one board: units, limits, safety) -> rig (the motors on the page) ->
routines (the tests) -> server (the HTTP server and the page in static/). It sits on top of the package's layers, and
imports nothing outside the standard library, python-can and pyserial.
"""
