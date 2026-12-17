// Connects to TT-Engine over and over the way the iPhone app does, to provoke
// restarts on connect. Build: swiftc -O scripts/ble_connect_test.swift -o /tmp/blect
// Run from a terminal that has Bluetooth permission: blect [cycles] [hold s] [pause s]
import CoreBluetooth
import Foundation

let args = CommandLine.arguments
let cycles = args.count > 1 ? Int(args[1])! : 20
let hold = args.count > 2 ? Double(args[2])! : 3
let pause = args.count > 3 ? Double(args[3])! : 2
func id(_ n: Int) -> CBUUID { CBUUID(string: "4f48010\(n)-0000-4c44-8000-4f70656e4844") }
let fmt = DateFormatter()
fmt.dateFormat = "HH:mm:ss.SSS"
setvbuf(stdout, nil, _IOLBF, 0)
func log(_ s: String) { print(fmt.string(from: Date()), s) }

final class T: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate {
  var c: CBCentralManager!
  var p: CBPeripheral?
  var n = 0, got = 0, wanted = false, up = -1
  override init() { super.init(); c = CBCentralManager(delegate: self, queue: .main) }
  func scan() { c.scanForPeripherals(withServices: [id(1)]) }
  func centralManagerDidUpdateState(_ m: CBCentralManager) {
    log("bluetooth state \(m.state.rawValue) (5 = on, 3 = no permission)")
    if m.state == .poweredOn { scan() } else if m.state == .unauthorized { exit(2) }
  }
  func centralManager(_ m: CBCentralManager, didDiscover q: CBPeripheral, advertisementData: [String: Any], rssi: NSNumber) {
    guard p == nil else { return }
    m.stopScan(); p = q; q.delegate = self; n += 1; got = 0; wanted = false
    log("cycle \(n): connecting, rssi \(rssi)")
    m.connect(q)
  }
  func centralManager(_ m: CBCentralManager, didConnect q: CBPeripheral) { q.discoverServices([id(1)]) }
  func peripheral(_ q: CBPeripheral, didDiscoverServices e: Error?) {
    if let s = q.services?.first { q.discoverCharacteristics([id(4), id(2), id(3)], for: s) }
  }
  func peripheral(_ q: CBPeripheral, didDiscoverCharacteristicsFor s: CBService, error: Error?) {
    for ch in s.characteristics ?? [] {
      if ch.uuid == id(4) { q.readValue(for: ch); q.setNotifyValue(true, for: ch) }
      if ch.uuid == id(3) { q.setNotifyValue(true, for: ch) }
    }
    DispatchQueue.main.asyncAfter(deadline: .now() + hold) { self.wanted = true; self.c.cancelPeripheralConnection(q) }
  }
  func peripheral(_ q: CBPeripheral, didUpdateValueFor ch: CBCharacteristic, error: Error?) {
    guard let d = ch.value, d.count >= 24 else { return }
    got += 1
    let u = Int(d[22]) | Int(d[23]) << 8
    if up >= 0 && u < up { log("*** BOARD RESTARTED (uptime \(up) -> \(u) s)") }
    up = u
  }
  func done(_ why: String) {
    log("cycle \(n): \(wanted ? "closed" : "*** LOST") \(why) packets \(got) uptime \(up)")
    p = nil
    if n >= cycles { exit(0) }
    DispatchQueue.main.asyncAfter(deadline: .now() + pause) { self.scan() }
  }
  func centralManager(_ m: CBCentralManager, didDisconnectPeripheral q: CBPeripheral, error e: Error?) { done(e?.localizedDescription ?? "") }
  func centralManager(_ m: CBCentralManager, didFailToConnect q: CBPeripheral, error e: Error?) { done("connect failed \(e?.localizedDescription ?? "")") }
}
let t = T()
RunLoop.main.run()
