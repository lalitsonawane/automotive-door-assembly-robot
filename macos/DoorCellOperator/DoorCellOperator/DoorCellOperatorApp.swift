import SwiftUI

@main
struct DoorCellOperatorApp: App {
    var body: some Scene {
        WindowGroup("Door Cell Operator") {
            ContentView()
                .frame(minWidth: 1100, minHeight: 720)
        }
        .defaultSize(width: 1280, height: 800)
        .commands {
            CommandMenu("Cell") {
                Text("Pick & Fit  P")
                Text("Home  H")
                Text("Latch  L")
                Text("Reset  R")
                Text("Auto-Demo  A")
                Text("Abort  Esc")
            }
        }
    }
}
