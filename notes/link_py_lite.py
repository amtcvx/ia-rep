#!/usr/bin/env python3

"""
/home/pprz/Projects/paparazzi/sw/ground_segment/tmtc/link_py.py  
   -ac 120:127.0.0.1:4242:4243 

This program aims to be used in place of link.ml, link_combiner.py, pprzlink_proxy.py (UDP-only version)
"""

import os
import sys
import threading
import time
from argparse import ArgumentParser

# if PAPARAZZI_SRC not set, then assume the tree containing this
# file is a reasonable substitute
PAPARAZZI_HOME = os.getenv("PAPARAZZI_HOME", os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../')))
sys.path.append(PAPARAZZI_HOME + "/var/lib/python")

from ivy.std_api import IvySendMsg
import pprzlink.udp
import pprzlink.ivy
import pprzlink.messages_xml_map as messages_xml_map
import pprzlink.message as message

DEFAULT_ADDRESS = "127.0.0.1"
PING_PERIOD = 5.0
STATUS_PERIOD = 1.0


class DownLinkStatus:

  def __init__(self, ac_id, address='127.0.0.1'):
    self.ac_id = ac_id
    self.address = address
    self.rx_bytes = 0
    self.rx_msgs = 0
    self.tx_msgs = 0
    self.run_time = 0
    self.last_rx_bytes = 0
    self.last_rx_msgs = 0
    self.last_msg_time = 0
    self.last_ping_time = 0
    self.last_pong_time = 0


class UDPLink:

  def __init__(self, acs):
    self.link_id = -1
    self.link_name = "UDPLink"
    self.ac_downlink_status = {}
    self.interfaces = []
    for ac in acs:
      ac_id = int(ac[0])
      self.ac_downlink_status[ac_id] = DownLinkStatus(ac_id, ac[1])
      self.interfaces.append((
          ac_id,
          ac[1],
          pprzlink.udp.UdpMessagesInterface(
              self.proccess_downlink_msg, False, int(ac[3]), int(ac[2])
          ),
      ))

  def proccess_downlink_msg(self, sender, address, msg, length, receiver_id=None, component_id=None):
    if sender not in self.ac_downlink_status:
      self.ac_downlink_status[sender] = DownLinkStatus(sender, address)
    msg_string = msg.payload_to_ivy_string()
    IvySendMsg(f"{sender} {msg.name} {msg_string}")
    self.ac_downlink_status[sender].rx_msgs += 1
    self.ac_downlink_status[sender].rx_bytes += len(msg_string)
    self.ac_downlink_status[sender].last_msg_time = time.time()
    if msg.name == "PONG":
      self.ac_downlink_status[sender].last_pong_time = (
          time.time() - self.ac_downlink_status[sender].last_ping_time
      )

  def start(self):
    for elt in self.interfaces:
      elt[2].start()

  def join(self, arg=None):
    for elt in self.interfaces:
      elt[2].join(arg)

  def stop(self):
    for elt in self.interfaces:
      elt[2].stop()

  def send(self, ac_id, msg):
    for elt in self.interfaces:
      if elt[0] == ac_id:
        elt[2].send(msg, 0, elt[1], elt[0])
        self.ac_downlink_status[elt[0]].tx_msgs += 1

  def sendPing(self, ping_time):
    msg = message.PprzMessage('datalink', 'PING')
    for elt in self.interfaces:
      elt[2].send(msg, 0, elt[1], elt[0])
      self.ac_downlink_status[elt[0]].last_ping_time = ping_time


class CTRLink:

  def __init__(self, args):
    self.udp = False
    self.args = args
    self.acs = []
    for ac in args.acs_conf:
      a = ac.split(':')
      if len(a) == 3:
        a.insert(1, DEFAULT_ADDRESS)
      elif len(a) != 4:
        print("invalid number of AC conf parameters")
        sys.exit(1)
      self.acs.append(a)

    if len(self.acs) != 0:
      self.udp = True

    if self.udp:
      messages_xml_map.parse_messages()
      self.ivy = pprzlink.ivy.IvyMessagesInterface("LinkPy", True, False, args.bus)
      self.udp_interface = UDPLink(self.acs)
      self.ping_timer = threading.Timer(PING_PERIOD, self.sendPing)
      self.status_timer = threading.Timer(STATUS_PERIOD, self.sendStatus)

  def run(self):
    try:
      self.ivy.start()
      if self.udp:
        self.udp_interface.start()

      self.ping_timer.start()
      self.status_timer.start()
      self.initial_ivy_binds()

      while True:
        time.sleep(0.5)

    except (KeyboardInterrupt, SystemExit):
      print('Shutting down...')
      self.ping_timer.cancel()
      self.status_timer.cancel()
      if self.udp:
        self.udp_interface.stop()
      self.ivy.stop()
      sys.exit(0)

  def initial_ivy_binds(self):
    messages_datalink = messages_xml_map.get_msgs("datalink")
    for msg in messages_datalink:
      self.ivy.subscribe(self.proccess_uplink_msg, message.PprzMessage("datalink", msg))

  def sendPing(self):
    ping_time = time.time()
    self.ping_timer = threading.Timer(PING_PERIOD, self.sendPing)
    self.ping_timer.start()
    if self.udp:
      self.udp_interface.sendPing(ping_time)

  def sendStatus(self):
    self.status_timer = threading.Timer(STATUS_PERIOD, self.sendStatus)
    self.status_timer.start()
    if self.udp:
      self.sendStatusIvy(self.udp_interface)

  def sendStatusIvy(self, interface):
    downlink = interface.ac_downlink_status
    for item in downlink:
      value = downlink[item]
      self.ivy.send(
          "link LINK_REPORT %i %i %i %i %i %i %i %i %i %i %i"
          % (
              value.ac_id,
              -1,
              value.run_time,
              time.time() - value.last_msg_time,
              value.rx_bytes,
              value.rx_msgs,
              0,
              value.rx_bytes - value.last_rx_bytes,
              value.rx_msgs - value.last_rx_msgs,
              value.tx_msgs,
              1000 * value.last_pong_time,
          )
      )
      value.last_rx_bytes = value.rx_bytes
      value.last_rx_msgs = value.rx_msgs
      value.run_time = value.run_time + 1

  def proccess_uplink_msg(self, ac_id, msg):
    if self.udp:
      self.udp_interface.send(int(ac_id), msg)


if __name__ == '__main__':
  parser = ArgumentParser(description="UDP link for paparazzi (python version)")
  parser.add_argument(
      '-ac',
      dest='acs_conf',
      action='append',
      default=[],
      help="AC configuration with format ID:[IP:]PORT_OUT:PORT_IN (multiple possible)",
  )
  parser.add_argument(
      "--bus",
      default=pprzlink.ivy.IVY_BUS,
      help="Ivy bus. [default to system IVY bus]",
  )

  args = parser.parse_args()

  try:
    link = CTRLink(args)
    if link.udp:
      link.run()
  except ValueError as e:
    print(e)
