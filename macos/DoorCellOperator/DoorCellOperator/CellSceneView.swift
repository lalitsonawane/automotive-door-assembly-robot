import AppKit
import SceneKit
import SwiftUI

struct CellSceneView: NSViewRepresentable {
    @ObservedObject var controller: CellController

    func makeCoordinator() -> Coordinator {
        Coordinator()
    }

    func makeNSView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = context.coordinator.scene
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = false
        view.backgroundColor = NSColor(calibratedRed: 0.07, green: 0.10, blue: 0.13, alpha: 1)
        view.antialiasingMode = .multisampling4X
        context.coordinator.buildIfNeeded()
        view.pointOfView = context.coordinator.cameraNode
        return view
    }

    func updateNSView(_ nsView: SCNView, context: Context) {
        context.coordinator.apply(controller: controller)
        if nsView.pointOfView == nil {
            nsView.pointOfView = context.coordinator.cameraNode
        }
    }

    @MainActor
    final class Coordinator {
        let scene = SCNScene()
        let cameraNode = SCNNode()
        private var built = false
        private var carNode = SCNNode()
        private var andonNode = SCNNode()
        private var stationNodes: [StationNodes] = []
        private var biwLabel = SCNNode()

        struct StationNodes {
            var railCarriage: SCNNode
            var upperArm: SCNNode
            var forearm: SCNNode
            var eoat: SCNNode
            var door: SCNNode
            var belt: SCNNode
            var beltScroll: SCNNode
        }

        func buildIfNeeded() {
            guard !built else { return }
            built = true
            scene.background.contents = NSColor(calibratedRed: 0.07, green: 0.10, blue: 0.13, alpha: 1)
            addLights()
            addFloor()
            addCarConveyor()
            carNode = makeCar()
            scene.rootNode.addChildNode(carNode)
            andonNode = makeAndon()
            scene.rootNode.addChildNode(andonNode)
            stationNodes = [0, 1].map { makeStation($0) }
            cameraNode.camera = SCNCamera()
            cameraNode.camera?.zFar = 40
            cameraNode.camera?.zNear = 0.05
            cameraNode.camera?.fieldOfView = 48
            cameraNode.position = SCNVector3(3.8, 3.1, 4.6)
            cameraNode.look(at: SCNVector3(0.0, 0.35, -0.90))
            scene.rootNode.addChildNode(cameraNode)
        }

        func apply(controller: CellController) {
            buildIfNeeded()
            carNode.position = SCNVector3(controller.carX + controller.carXOffset, 0, -(CellConstants.carBaseY + controller.carYOffset))
            setAndon(controller.andon)
            setLabel(on: biwLabel, text: "BIW-\(String(format: "%02d", controller.biwIndex))")

            for station in controller.stations {
                guard station.id < stationNodes.count else { continue }
                let nodes = stationNodes[station.id]
                nodes.railCarriage.position.x = CGFloat(station.railX)
                poseArm(nodes, station: station)
                nodes.door.position = SCNVector3(station.doorX, station.doorZ, -station.doorY)
                nodes.door.eulerAngles.y = CGFloat(station.doorYaw)
                nodes.door.isHidden = false
                nodes.belt.isHidden = controller.feedMode != .conveyor
                if controller.feedMode == .conveyor {
                    let offset = CGFloat(Date().timeIntervalSinceReferenceDate * controller.beltSpeed * 0.35)
                    nodes.beltScroll.geometry?.firstMaterial?.diffuse.contentsTransform = SCNMatrix4MakeTranslation(offset, 0, 0)
                }
            }
        }

        private func poseArm(_ nodes: StationNodes, station: StationSnapshot) {
            let reach = hypot(station.tcpX - station.railX, station.tcpY - CellConstants.robotY[station.id])
            let lift = max(0.18, station.tcpZ - 0.34)
            nodes.upperArm.eulerAngles.z = CGFloat(-0.35 + min(0.7, lift))
            nodes.forearm.eulerAngles.z = CGFloat(0.55 - min(0.9, reach * 0.45))
            nodes.eoat.position = SCNVector3(
                station.tcpX - station.railX,
                station.tcpZ,
                -(station.tcpY - CellConstants.robotY[station.id])
            )
            let vac = nodes.eoat.childNode(withName: "vac", recursively: false)
            vac?.geometry?.firstMaterial?.emission.contents = station.vacuumOn
                ? NSColor(calibratedRed: 0.95, green: 0.75, blue: 0.15, alpha: 1)
                : NSColor.black
        }

        private func addLights() {
            let ambient = SCNNode()
            ambient.light = SCNLight()
            ambient.light?.type = .ambient
            ambient.light?.intensity = 350
            ambient.light?.color = NSColor(calibratedWhite: 0.72, alpha: 1)
            scene.rootNode.addChildNode(ambient)

            let key = SCNNode()
            key.light = SCNLight()
            key.light?.type = .directional
            key.light?.intensity = 850
            key.light?.castsShadow = true
            key.eulerAngles = SCNVector3(-0.9, 0.6, 0)
            scene.rootNode.addChildNode(key)
        }

        private func addFloor() {
            let floor = SCNFloor()
            floor.reflectivity = 0.04
            floor.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.18, green: 0.20, blue: 0.23, alpha: 1)
            let node = SCNNode(geometry: floor)
            scene.rootNode.addChildNode(node)

            let tape = SCNBox(width: 2.4, height: 0.004, length: 0.04, chamferRadius: 0)
            tape.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.95, green: 0.76, blue: 0.08, alpha: 1)
            for z: CGFloat in [0.95, -2.55] {
                let n = SCNNode(geometry: tape)
                n.position = SCNVector3(0, 0.003, z)
                scene.rootNode.addChildNode(n)
            }
        }

        private func addCarConveyor() {
            let belt = SCNBox(width: 6.8, height: 0.04, length: 0.42, chamferRadius: 0.005)
            belt.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.12, green: 0.13, blue: 0.14, alpha: 1)
            let node = SCNNode(geometry: belt)
            node.position = SCNVector3(0, 0.02, -CGFloat(CellConstants.carBaseY))
            scene.rootNode.addChildNode(node)
        }

        private func makeCar() -> SCNNode {
            let root = SCNNode()
            let body = SCNBox(width: 1.44, height: 0.42, length: 0.68, chamferRadius: 0.02)
            body.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.86, green: 0.88, blue: 0.90, alpha: 1)
            let bodyNode = SCNNode(geometry: body)
            bodyNode.position = SCNVector3(0, 0.46, 0)
            root.addChildNode(bodyNode)

            let roof = SCNBox(width: 0.70, height: 0.05, length: 0.62, chamferRadius: 0.01)
            roof.firstMaterial?.diffuse.contents = NSColor(calibratedWhite: 0.82, alpha: 1)
            let roofNode = SCNNode(geometry: roof)
            roofNode.position = SCNVector3(-0.02, 0.78, 0)
            root.addChildNode(roofNode)

            for x: CGFloat in [-0.55, 0.55] {
                for z: CGFloat in [-0.26, 0.26] {
                    let skid = SCNCylinder(radius: 0.04, height: 0.24)
                    skid.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.95, green: 0.76, blue: 0.08, alpha: 1)
                    let n = SCNNode(geometry: skid)
                    n.position = SCNVector3(x, 0.12, z)
                    root.addChildNode(n)
                }
            }

            biwLabel = makeTextNode("BIW-01")
            biwLabel.position = SCNVector3(0, 0.88, 0.02)
            root.addChildNode(biwLabel)
            return root
        }

        private func makeAndon() -> SCNNode {
            let root = SCNNode()
            root.position = SCNVector3(1.05, 0, -0.15)
            let pole = SCNCylinder(radius: 0.018, height: 1.05)
            pole.firstMaterial?.diffuse.contents = NSColor(calibratedWhite: 0.25, alpha: 1)
            let poleNode = SCNNode(geometry: pole)
            poleNode.position = SCNVector3(0, 0.52, 0)
            root.addChildNode(poleNode)
            let colors: [(String, NSColor, CGFloat)] = [
                ("andon-red", NSColor.systemRed, 0.98),
                ("andon-amber", NSColor.systemYellow, 0.88),
                ("andon-green", NSColor.systemGreen, 0.78),
            ]
            for (name, color, y) in colors {
                let lamp = SCNSphere(radius: 0.045)
                lamp.firstMaterial?.diffuse.contents = color.withAlphaComponent(0.28)
                lamp.firstMaterial?.emission.contents = NSColor.black
                let n = SCNNode(geometry: lamp)
                n.name = name
                n.position = SCNVector3(0, y, 0)
                root.addChildNode(n)
            }
            return root
        }

        private func setAndon(_ signal: AndonSignal) {
            let map: [(String, Bool)] = [
                ("andon-red", signal == .red),
                ("andon-amber", signal == .amber),
                ("andon-green", signal == .green),
            ]
            for (name, on) in map {
                let node = andonNode.childNode(withName: name, recursively: false)
                let color: NSColor
                switch name {
                case "andon-red": color = .systemRed
                case "andon-amber": color = .systemYellow
                default: color = .systemGreen
                }
                node?.geometry?.firstMaterial?.diffuse.contents = color.withAlphaComponent(on ? 1 : 0.22)
                node?.geometry?.firstMaterial?.emission.contents = on ? color : NSColor.black
            }
        }

        private func makeStation(_ i: Int) -> StationNodes {
            let robotY = CGFloat(CellConstants.robotY[i])
            let stockY = CGFloat(CellConstants.stockDoorY[i])
            let conveyorY = CGFloat(CellConstants.conveyorY[i])
            let paint: NSColor = i == 0
                ? NSColor(calibratedRed: 0.14, green: 0.42, blue: 0.78, alpha: 1)
                : NSColor(calibratedRed: 0.74, green: 0.16, blue: 0.18, alpha: 1)

            let rail = SCNBox(width: 1.48, height: 0.07, length: 0.28, chamferRadius: 0.01)
            rail.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.16, green: 0.18, blue: 0.21, alpha: 1)
            let railNode = SCNNode(geometry: rail)
            railNode.position = SCNVector3(0, 0.035, -robotY)
            scene.rootNode.addChildNode(railNode)

            let carriage = SCNNode()
            carriage.position = SCNVector3(0, 0.09, -robotY)
            let plate = SCNBox(width: 0.32, height: 0.05, length: 0.26, chamferRadius: 0.008)
            plate.firstMaterial?.diffuse.contents = NSColor(calibratedWhite: 0.28, alpha: 1)
            carriage.addChildNode(SCNNode(geometry: plate))

            let turret = SCNCylinder(radius: 0.09, height: 0.12)
            turret.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.92, green: 0.36, blue: 0.07, alpha: 1)
            let turretNode = SCNNode(geometry: turret)
            turretNode.position = SCNVector3(0, 0.18, 0)
            carriage.addChildNode(turretNode)

            let upper = SCNCapsule(capRadius: 0.05, height: 0.42)
            upper.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.92, green: 0.36, blue: 0.07, alpha: 1)
            let upperArm = SCNNode(geometry: upper)
            upperArm.position = SCNVector3(0.04, 0.42, 0)
            carriage.addChildNode(upperArm)

            let fore = SCNCapsule(capRadius: 0.04, height: 0.32)
            fore.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.92, green: 0.36, blue: 0.07, alpha: 1)
            let forearm = SCNNode(geometry: fore)
            forearm.eulerAngles.x = .pi / 2
            forearm.position = SCNVector3(0.18, 0.62, 0)
            carriage.addChildNode(forearm)

            let eoat = SCNNode()
            let tool = SCNBox(width: 0.05, height: 0.04, length: 0.22, chamferRadius: 0.004)
            tool.firstMaterial?.diffuse.contents = NSColor(calibratedWhite: 0.55, alpha: 1)
            eoat.addChildNode(SCNNode(geometry: tool))
            let vac = SCNSphere(radius: 0.025)
            vac.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.88, green: 0.62, blue: 0.12, alpha: 1)
            let vacNode = SCNNode(geometry: vac)
            vacNode.name = "vac"
            vacNode.position = SCNVector3(0.04, 0, 0)
            eoat.addChildNode(vacNode)
            eoat.position = SCNVector3(0.22, 0.62, i == 0 ? 0.22 : -0.22)
            carriage.addChildNode(eoat)
            scene.rootNode.addChildNode(carriage)

            let rack = SCNBox(width: 1.28, height: 0.27, length: 0.28, chamferRadius: 0.01)
            rack.firstMaterial?.diffuse.contents = NSColor(calibratedWhite: 0.20, alpha: 1)
            let rackNode = SCNNode(geometry: rack)
            rackNode.position = SCNVector3(0, 0.135, -stockY)
            scene.rootNode.addChildNode(rackNode)

            let belt = SCNBox(width: 3.72, height: 0.05, length: 0.22, chamferRadius: 0.004)
            let beltMat = SCNMaterial()
            beltMat.diffuse.contents = NSColor(calibratedRed: 0.10, green: 0.10, blue: 0.11, alpha: 1)
            beltMat.diffuse.wrapS = .repeat
            belt.materials = [beltMat]
            let beltNode = SCNNode(geometry: belt)
            beltNode.position = SCNVector3(0, 0.30, -conveyorY)
            scene.rootNode.addChildNode(beltNode)

            let door = makeDoor(paint: paint, label: i == 0 ? "B0" : "B1")
            scene.rootNode.addChildNode(door)

            return StationNodes(
                railCarriage: carriage,
                upperArm: upperArm,
                forearm: forearm,
                eoat: eoat,
                door: door,
                belt: beltNode,
                beltScroll: beltNode
            )
        }

        private func makeDoor(paint: NSColor, label: String) -> SCNNode {
            let root = SCNNode()
            let shell = SCNBox(width: 0.48, height: 0.28, length: 0.044, chamferRadius: 0.006)
            shell.firstMaterial?.diffuse.contents = paint
            let shellNode = SCNNode(geometry: shell)
            shellNode.position = SCNVector3(0, -0.04, 0)
            root.addChildNode(shellNode)
            let glass = SCNBox(width: 0.40, height: 0.16, length: 0.01, chamferRadius: 0.002)
            glass.firstMaterial?.diffuse.contents = NSColor(calibratedRed: 0.10, green: 0.16, blue: 0.21, alpha: 0.55)
            glass.firstMaterial?.transparency = 0.55
            let glassNode = SCNNode(geometry: glass)
            glassNode.position = SCNVector3(0, 0.18, 0)
            root.addChildNode(glassNode)
            let tag = makeTextNode(label)
            tag.position = SCNVector3(0, 0.02, 0.04)
            root.addChildNode(tag)
            return root
        }

        private func makeTextNode(_ string: String) -> SCNNode {
            let text = SCNText(string: string, extrusionDepth: 0.2)
            text.font = NSFont.systemFont(ofSize: 6, weight: .semibold)
            text.firstMaterial?.diffuse.contents = NSColor.white
            text.flatness = 0.2
            let node = SCNNode(geometry: text)
            node.scale = SCNVector3(0.008, 0.008, 0.008)
            let (min, max) = node.boundingBox
            node.pivot = SCNMatrix4MakeTranslation((max.x + min.x) / 2, min.y, 0)
            return node
        }

        private func setLabel(on node: SCNNode, text: String) {
            (node.geometry as? SCNText)?.string = text
        }
    }
}
