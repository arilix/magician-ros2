from dobot_driver.interface import Interface
from dobot_driver.port import resolve_port

bot = Interface(resolve_port())
