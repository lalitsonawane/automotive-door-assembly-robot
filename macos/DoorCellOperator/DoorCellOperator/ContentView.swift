import AppKit
import SwiftUI

struct ContentView: View {
    @StateObject private var controller = CellController()

    var body: some View {
        HSplitView {
            OperatorDashboardView(controller: controller)
                .frame(minWidth: 340, idealWidth: 380, maxWidth: 460)
            ZStack(alignment: .topLeading) {
                CellSceneView(controller: controller)
                VStack(alignment: .leading, spacing: 4) {
                    Text("Dual-side cell · drag to orbit · scroll to zoom")
                        .font(.caption)
                        .padding(.horizontal, 8)
                        .padding(.vertical, 4)
                        .background(.black.opacity(0.45))
                        .foregroundStyle(.white)
                        .clipShape(RoundedRectangle(cornerRadius: 6))
                    Text("Bay 0 Right (−Y) Blue · Bay 1 Left (+Y) Crimson · car line +X")
                        .font(.caption2)
                        .padding(.horizontal, 8)
                        .padding(.vertical, 3)
                        .background(.black.opacity(0.35))
                        .foregroundStyle(.white.opacity(0.9))
                        .clipShape(RoundedRectangle(cornerRadius: 6))
                }
                .padding(12)
            }
            .frame(minWidth: 520)
        }
        .background(Color(red: 0.059, green: 0.075, blue: 0.094))
        .onAppear {
            NSApp.activate(ignoringOtherApps: true)
        }
        .onReceive(NotificationCenter.default.publisher(for: NSApplication.didBecomeActiveNotification)) { _ in
            // Keep Auto-Demo shortcut available after window focus.
        }
        .background(shortcutCatcher)
    }

    private var shortcutCatcher: some View {
        Button("Toggle Auto-Demo") {
            controller.autoDemo.toggle()
            controller.actionFeedback = controller.autoDemo ? "Auto-Demo on" : "Auto-Demo off"
        }
        .keyboardShortcut("a", modifiers: [])
        .opacity(0)
        .frame(width: 0, height: 0)
        .accessibilityHidden(true)
    }
}
