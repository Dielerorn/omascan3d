import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import Omascan3D

ApplicationWindow {
    id: win
    width: 1240
    height: 860
    minimumWidth: 900
    minimumHeight: 600
    visible: true
    title: "Omascan3D"
    color: "#0e0e10"

    Material.theme: Material.Dark
    Material.accent: theme.accent
    Material.roundedScale: theme.radius

    property bool helpVisible: false
    property bool newConfirmVisible: false
    property bool quitConfirmVisible: false
    property bool quitting: false
    readonly property bool overlayOpen: helpVisible || newConfirmVisible || quitConfirmVisible
    readonly property bool hasScan: backend.points > 0
    readonly property bool busy: backend.exporting || backend.findingPieces

    // The distances the lasers are in focus at, in millimetres.
    readonly property real nearLimit: 200
    readonly property real farLimit: 400

    // Numbers the way the chosen language writes them.
    function number(value, decimals) {
        return value.toLocaleString(Qt.locale(translator.language), 'f', decimals);
    }

    function requestNew() {
        if (!win.hasScan)
            return;
        if (backend.unsaved)
            win.newConfirmVisible = true;
        else
            backend.newScan();
    }

    function requestQuit() {
        if (backend.unsaved && !backend.exporting)
            win.quitConfirmVisible = true;
        else
            forceQuit();
    }

    function forceQuit() {
        win.quitting = true;
        Qt.quit();
    }

    onClosing: (close) => {
        if (!win.quitting && backend.unsaved) {
            close.accepted = false;
            win.quitConfirmVisible = true;
        }
    }

    // What the scanner is doing, in one line.
    readonly property string headline: {
        if (!backend.connected)
            return qsTr("Connect the Raptor Pro");
        if (backend.exporting)
            return qsTr("Exporting…");
        if (backend.findingPieces)
            return qsTr("Looking for missing pieces…");
        if (backend.scanning) {
            if (backend.tracked)
                return qsTr("Scanning");
            return backend.mapMarkers > 0 ? qsTr("Lost track") : qsTr("Looking for markers");
        }
        return win.hasScan ? qsTr("Paused") : qsTr("Ready");
    }
    readonly property string guidance: {
        if (!backend.connected)
            return backend.problem !== "" ? backend.problem : qsTr("Plug the scanner into a USB 3 port.");
        if (backend.scanning) {
            if (backend.tracked)
                return qsTr("Move slowly and keep at least four markers in view.");
            if (backend.mapMarkers > 0)
                return qsTr("Point back at a part you have already scanned.");
            return win.dullDots ? win.dullHint : qsTr("At least four marker dots must be in view to start.");
        }
        if (win.hasScan)
            return qsTr("Space continues, E exports, N starts over.");
        return win.dullDots ? win.dullHint : qsTr("Aim at the object from about 30 cm, then press Space.");
    }
    // Marker dots are in view, but too few of them shine to start a scan by.
    readonly property bool dullDots: backend.connected && backend.markersSeen < 4 && backend.markersDull > 0
    readonly property string dullHint: qsTr("Some marker dots in view are not shining, so they cannot be used. Wipe them clean: scanning spray and dust dull them.")
    readonly property color stateColor: !backend.connected ? "#7a7a80"
        : backend.scanning ? (backend.tracked ? "#5ad67d" : "#ff9f43") : "#d6d6da"

    Shortcut { sequence: "Space"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.toggleScan() }
    Shortcut { sequence: "N"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: win.requestNew() }
    Shortcut { sequence: "E"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.exportScan() }
    Shortcut { sequence: "M"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.findPieces() }
    Shortcut { sequence: "R"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: cloudView.resetView() }
    Shortcut { sequence: "A"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.autoPower = !backend.autoPower }
    Shortcut { sequence: "B"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.hideBase = !backend.hideBase }
    Shortcut { sequence: "G"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: backend.glossy = !backend.glossy }
    Shortcut {
        sequence: "["; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen
        onActivated: { backend.autoPower = false; backend.laserPower = backend.laserPower - 5 }
    }
    Shortcut {
        sequence: "]"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen
        onActivated: { backend.autoPower = false; backend.laserPower = backend.laserPower + 5 }
    }
    // Off while a dialog is up, so the quit confirmation's own Q can answer.
    Shortcut { sequence: "Q"; context: Qt.ApplicationShortcut; enabled: !win.overlayOpen; onActivated: win.requestQuit() }
    Shortcut {
        sequence: "?"; context: Qt.ApplicationShortcut
        onActivated: if (!win.newConfirmVisible && !win.quitConfirmVisible) win.helpVisible = !win.helpVisible
    }
    Shortcut {
        sequence: "Escape"; context: Qt.ApplicationShortcut
        onActivated: {
            if (win.quitConfirmVisible) win.quitConfirmVisible = false;
            else if (win.newConfirmVisible) win.newConfirmVisible = false;
            else if (win.helpVisible) win.helpVisible = false;
        }
    }

    // Right-to-left languages mirror the window; the Translator sets the
    // application's layout direction.
    Item {
        anchors.fill: parent
        LayoutMirroring.enabled: Qt.application.layoutDirection === Qt.RightToLeft
        LayoutMirroring.childrenInherit: true

        // --- the scan ---
        CloudView {
            id: cloudView
            anchors.left: parent.left
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            anchors.right: side.left
            source: backend
            accent: theme.accent
        }

        Column {
            anchors.left: cloudView.left
            anchors.top: cloudView.top
            anchors.margins: 20
            spacing: 4
            Row {
                spacing: 10
                Rectangle {
                    width: 10; height: 10; radius: 5
                    anchors.verticalCenter: parent.verticalCenter
                    color: win.stateColor
                }
                Label {
                    text: win.headline
                    color: "white"
                    font.pixelSize: 20
                    font.weight: Font.DemiBold
                }
            }
            Label {
                text: win.guidance
                color: "#a0a0a8"
                font.pixelSize: 13
                width: Math.min(implicitWidth, cloudView.width - 40)
                wrapMode: Text.WordWrap
            }
        }

        Label {
            anchors.left: cloudView.left
            anchors.right: helpButton.left
            anchors.bottom: cloudView.bottom
            anchors.margins: 20
            visible: backend.notice !== ""
            text: backend.notice
            color: "#d6d6da"
            font.pixelSize: 13
            wrapMode: Text.WordWrap
        }

        // --- the side panel ---
        Rectangle {
            id: side
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            anchors.right: parent.right
            width: 340
            color: "#151517"

            Rectangle { anchors.left: parent.left; width: 1; height: parent.height; color: "#26262a" }

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 16
                spacing: 12

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: width * 600 / 960
                    color: "#0a0a0b"
                    radius: Math.min(4, theme.radius)
                    clip: true
                    PreviewItem {
                        anchors.fill: parent
                        source: backend
                        visible: backend.connected
                    }
                    Label {
                        anchors.centerIn: parent
                        visible: !backend.connected
                        text: qsTr("No scanner")
                        color: "#5a5a60"
                        font.pixelSize: 13
                    }
                    Tip { text: qsTr("What the scanner's left camera sees. Laser lines it has recognised are tinted, marker dots are circled: green once it knows where it is, amber before, red when a dot does not shine and cannot be used.") }
                }

                // Everything between the picture and the buttons scrolls
                // when the window is too short to show it all.
                Flickable {
                    id: settings
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    contentHeight: settingsColumn.implicitHeight
                    boundsBehavior: Flickable.StopAtBounds
                    readonly property bool scrolls: contentHeight > height + 1
                    ScrollBar.vertical: ScrollBar {
                        id: settingsBar
                        policy: settings.scrolls ? ScrollBar.AlwaysOn : ScrollBar.AlwaysOff
                    }

                    Column {
                        id: settingsColumn
                        // Clear of the scroll bar when there is one.
                        width: settings.width - (settings.scrolls ? settingsBar.width + 8 : 0)
                        spacing: 8

                        // Distance: where the object is against where the lasers are sharp.
                        Item {
                            width: parent.width
                            implicitHeight: distanceColumn.implicitHeight
                            Column {
                                id: distanceColumn
                                width: parent.width
                                spacing: 6
                                RowLayout {
                                    width: parent.width
                                    Label { text: qsTr("Distance"); color: "#a0a0a8"; font.pixelSize: 12 }
                                    Item { Layout.fillWidth: true }
                                    Label {
                                        text: backend.distance > 0 ? qsTr("%1 cm").arg(win.number(backend.distance / 10, 0)) : "–"
                                        color: backend.distance <= 0 ? "#7a7a80"
                                             : (backend.distance < win.nearLimit || backend.distance > win.farLimit) ? "#ff9f43" : "#5ad67d"
                                        font.pixelSize: 13
                                        font.weight: Font.DemiBold
                                    }
                                }
                                Item {
                                    id: gauge
                                    width: parent.width
                                    height: 8
                                    readonly property real low: 100
                                    readonly property real high: 600
                                    function at(mm) { return Math.max(0, Math.min(1, (mm - low) / (high - low))) * width }
                                    Rectangle { anchors.fill: parent; color: "#26262a"; radius: Math.min(4, theme.radius) }
                                    Rectangle {
                                        x: gauge.at(win.nearLimit)
                                        width: gauge.at(win.farLimit) - x
                                        height: parent.height
                                        color: "#2d5a3a"
                                    }
                                    Rectangle {
                                        visible: backend.distance > 0
                                        x: gauge.at(backend.distance) - 2
                                        y: -3
                                        width: 4
                                        height: 14
                                        color: "white"
                                    }
                                }
                            }
                            Tip { text: qsTr("How far away the surface under the lasers is. The green stretch, 20 to 40 cm, is where the lines are sharp.") }
                        }

                        StatRow {
                            width: parent.width
                            label: qsTr("Markers in view")
                            value: (backend.scanning ? qsTr("%1 of %2 known").arg(backend.markersMatched).arg(backend.markersSeen)
                                                     : String(backend.markersSeen))
                                   + (backend.markersDull > 0 ? " · " + qsTr("%1 dull").arg(backend.markersDull) : "")
                            valueColor: backend.markersSeen >= 4 ? "white" : "#ff9f43"
                            tip: qsTr("Marker dots both cameras can see right now. Four are needed to start; three that are already known keep a scan going. A dull dot is in view but does not shine, and counts for nothing until it is wiped clean.")
                        }
                        StatRow {
                            width: parent.width
                            label: qsTr("Markers mapped")
                            value: String(backend.mapMarkers)
                            tip: qsTr("Marker dots this scan has placed so far. The scanner finds its way by them, so more of them, spread around, means steadier tracking.")
                        }
                        StatRow {
                            width: parent.width
                            label: qsTr("Points")
                            value: win.number(backend.points, 0)
                            tip: qsTr("Surface points measured so far, with repeats of the same spot merged.")
                        }
                        StatRow {
                            width: parent.width
                            label: qsTr("Marker fit")
                            value: backend.tracked && backend.markerError > 0 ? qsTr("%1 mm").arg(win.number(backend.markerError, 2)) : "–"
                            tip: qsTr("How closely the dots seen in this frame land on where the scan has them. Under 0.1 mm is good; a rising figure means a dot has moved.")
                        }

                        Rectangle { width: parent.width; height: 1; color: "#26262a" }

                        Label { text: qsTr("Surface"); color: "#a0a0a8"; font.pixelSize: 12 }
                        Segmented {
                            width: parent.width
                            current: backend.glossy ? 1 : 0
                            options: [
                                { text: qsTr("Matte"), tip: qsTr("For bare clay, wood, fabric, paint, or anything dusted with scanning spray. Keeps every laser line it can match.") },
                                { text: qsTr("Glossy"), tip: qsTr("For glaze, polish and other shiny finishes. Ignores glare and stray reflections, at the cost of fewer points: sweep more slowly and from more angles. (G)") }
                            ]
                            onChosen: (index) => backend.glossy = index === 1
                        }

                        Item {
                            width: parent.width
                            implicitHeight: powerColumn.implicitHeight
                            Column {
                                id: powerColumn
                                width: parent.width
                                RowLayout {
                                    width: parent.width
                                    Label { text: qsTr("Laser power"); color: "#a0a0a8"; font.pixelSize: 12 }
                                    Item { Layout.fillWidth: true }
                                    Label {
                                        text: backend.autoPower ? qsTr("Auto · %1%").arg(backend.laserPower) : qsTr("%1%").arg(backend.laserPower)
                                        color: "white"
                                        font.pixelSize: 12
                                    }
                                }
                                Slider {
                                    width: parent.width
                                    height: 30
                                    from: 0; to: 100; stepSize: 1
                                    value: backend.laserPower
                                    onMoved: { backend.autoPower = false; backend.laserPower = value }
                                }
                            }
                            Tip { text: qsTr("How hard the lasers are driven. On Auto it follows the surface: up for dark ones, down for pale ones. Drag to set it yourself; A returns to Auto, [ and ] step it.") }
                        }

                        Item {
                            width: parent.width
                            implicitHeight: lightColumn.implicitHeight
                            Column {
                                id: lightColumn
                                width: parent.width
                                RowLayout {
                                    width: parent.width
                                    Label { text: qsTr("Marker light"); color: "#a0a0a8"; font.pixelSize: 12 }
                                    Item { Layout.fillWidth: true }
                                    Label { text: qsTr("%1%").arg(backend.markerLight); color: "white"; font.pixelSize: 12 }
                                }
                                Slider {
                                    width: parent.width
                                    height: 30
                                    from: 0; to: 100; stepSize: 5
                                    value: backend.markerLight
                                    onMoved: backend.markerLight = value
                                }
                            }
                            Tip { text: qsTr("Brightness of the ring light that makes the marker dots shine. Raise it if dots go unnoticed; lower it if a glossy surface throws the light back.") }
                        }

                        Item {
                            width: parent.width
                            implicitHeight: baseRow.implicitHeight
                            RowLayout {
                                id: baseRow
                                width: parent.width
                                Label {
                                    Layout.fillWidth: true
                                    text: qsTr("Hide what it stands on")
                                    color: "#a0a0a8"
                                    font.pixelSize: 12
                                    wrapMode: Text.WordWrap
                                }
                                Switch {
                                    checked: backend.hideBase
                                    onToggled: backend.hideBase = checked
                                }
                            }
                            Tip { text: qsTr("Leaves the table or board, and the marker dots on it, out of the view and out of exported files. (B)") }
                        }

                        Rectangle { width: parent.width; height: 1; color: "#26262a" }

                        Label { text: qsTr("Missing pieces"); color: "#a0a0a8"; font.pixelSize: 12 }
                        Segmented {
                            width: parent.width
                            current: backend.roundShape ? 1 : 0
                            options: [
                                { text: qsTr("Irregular"), tip: qsTr("For hand-built or uneven pieces. A gap is filled by carrying the wall around it smoothly across, and the rim is bridged from one side of the break to the other.") },
                                { text: qsTr("Round"), tip: qsTr("For pieces thrown on a wheel. A gap is filled from the piece's own profile, spun around its axis, which also rebuilds large missing parts. The piece must stand upright.") }
                            ]
                            onChosen: (index) => backend.roundShape = index === 1
                        }

                        Item {
                            width: parent.width
                            implicitHeight: seamColumn.implicitHeight
                            Column {
                                id: seamColumn
                                width: parent.width
                                RowLayout {
                                    width: parent.width
                                    Label { text: qsTr("Seam"); color: "#a0a0a8"; font.pixelSize: 12 }
                                    Item { Layout.fillWidth: true }
                                    Label { text: qsTr("%1 mm").arg(win.number(backend.seam, 1)); color: "white"; font.pixelSize: 12 }
                                }
                                Slider {
                                    width: parent.width
                                    height: 30
                                    from: 0; to: 2; stepSize: 0.1
                                    value: backend.seam
                                    onMoved: backend.seam = value
                                }
                            }
                            Tip { text: qsTr("The gap left between a rebuilt piece and the break, all the way round: room for the adhesive, and the line the gold goes in. Find the pieces again after changing it.") }
                        }

                        Item {
                            width: parent.width
                            implicitHeight: findButton.implicitHeight
                            DialogButton {
                                id: findButton
                                width: parent.width
                                enabled: win.hasScan && !win.busy
                                text: backend.findingPieces ? qsTr("Looking…") : qsTr("Find missing pieces")
                                onClicked: backend.findPieces()
                            }
                            Tip { text: qsTr("Looks for gaps in the wall and builds a printable piece for each, shown in colour. The piece must stand on a flat surface that is in the scan, with the wall scanned inside and out around each break. (M)") }
                        }

                        Label {
                            width: parent.width
                            visible: backend.pieceCount > 0
                            text: qsTr("%n pieces", "", backend.pieceCount) + " · "
                                + qsTr("largest %1 cm³, %2 cm³ in all").arg(win.number(backend.largestPiece, 1)).arg(win.number(backend.piecesVolume, 1))
                            color: "white"
                            font.pixelSize: 12
                            wrapMode: Text.WordWrap
                        }
                    }
                }

                Label {
                    Layout.fillWidth: true
                    visible: backend.connected
                    text: backend.deviceName
                    color: "#5a5a60"
                    font.pixelSize: 11
                    elide: Text.ElideRight
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 10
                    DialogButton {
                        Layout.fillWidth: true
                        primary: true
                        enabled: backend.connected && !win.busy
                        text: backend.scanning ? qsTr("Pause") : (win.hasScan ? qsTr("Continue") : qsTr("Scan"))
                        onClicked: backend.toggleScan()
                        Tip { text: qsTr("Starts measuring, pauses, or carries on where the scan left off. (Space)") }
                    }
                    DialogButton {
                        text: qsTr("New")
                        enabled: win.hasScan && !win.busy
                        onClicked: win.requestNew()
                        Tip { text: qsTr("Throws this scan away and starts an empty one. (N)") }
                    }
                    DialogButton {
                        text: qsTr("Export")
                        enabled: win.hasScan && !win.busy
                        onClicked: backend.exportScan()
                        Tip { text: qsTr("Saves the scan: as a surface (STL) for slicers and modelling, or as points (PLY). Rebuilt missing pieces are saved beside it, one STL each. (E)") }
                    }
                }
            }
        }

        // --- help button ---
        Rectangle {
            id: helpButton
            anchors.right: side.left
            anchors.bottom: parent.bottom
            anchors.margins: 16
            width: 28; height: 28; radius: 14
            color: helpHover.hovered ? "#2c2c2f" : "#1c1c1e"
            border.width: 1
            border.color: "#3a3a3e"
            Text {
                anchors.centerIn: parent
                text: "?"
                color: helpHover.hovered ? "white" : "#7a7a80"
                font.pixelSize: 14
                font.weight: Font.DemiBold
            }
            HoverHandler { id: helpHover; cursorShape: Qt.PointingHandCursor }
            TapHandler { onTapped: win.helpVisible = !win.helpVisible }
            Tip { text: qsTr("Keyboard shortcuts (?)") }
        }

        // --- hotkey overlay ---
        Rectangle {
            visible: win.helpVisible
            anchors.fill: parent
            color: "#cc000000"

            MouseArea { anchors.fill: parent; onClicked: win.helpVisible = false }

            DialogPanel {
                anchors.centerIn: parent
                width: helpColumn.width + 56
                height: helpColumn.height + 48

                Column {
                    id: helpColumn
                    anchors.centerIn: parent
                    spacing: 10

                    Label {
                        text: qsTr("Keyboard shortcuts")
                        color: "white"
                        font.pixelSize: 16
                        font.weight: Font.DemiBold
                        bottomPadding: 8
                    }
                    Repeater {
                        model: [
                            { keys: "Space", action: qsTr("Start, pause or continue scanning") },
                            { keys: "E", action: qsTr("Export the scan") },
                            { keys: "N", action: qsTr("Start a new scan") },
                            { keys: "M", action: qsTr("Find missing pieces") },
                            { keys: "R", action: qsTr("Reset the view") },
                            { keys: "G", action: qsTr("Matte or glossy surface") },
                            { keys: "B", action: qsTr("Hide or show the surface the object stands on") },
                            { keys: "A", action: qsTr("Automatic laser power on / off") },
                            { keys: "[ / ]", action: qsTr("Less / more laser power") },
                            { keys: qsTr("Drag"), action: qsTr("Orbit; right-drag pans, the wheel zooms") },
                            { keys: "Q", action: qsTr("Quit") },
                            { keys: "?", action: qsTr("Show these shortcuts") }
                        ]
                        delegate: Row {
                            spacing: 18
                            Label {
                                width: 90
                                horizontalAlignment: Text.AlignRight
                                text: modelData.keys
                                color: theme.accent
                                font.pixelSize: 13
                                font.family: "monospace"
                            }
                            Label { text: modelData.action; color: "#d6d6da"; font.pixelSize: 13 }
                        }
                    }
                }
            }
        }

        ConfirmDialog {
            visible: win.newConfirmVisible
            title: qsTr("Unexported scan")
            message: qsTr("Starting over discards this scan. Start a new one anyway?")
            buttons: [
                { text: qsTr("Keep scanning"), mnemonic: "K" },
                { text: qsTr("New scan"), mnemonic: "N", primary: true }
            ]
            onDismissed: win.newConfirmVisible = false
            onChosen: (index) => {
                win.newConfirmVisible = false;
                if (index === 1)
                    backend.newScan();
            }
        }

        ConfirmDialog {
            visible: win.quitConfirmVisible
            title: qsTr("Unexported scan")
            message: qsTr("This scan hasn't been exported. Quit anyway?")
            buttons: [
                { text: qsTr("Cancel"), mnemonic: "C" },
                { text: qsTr("Quit"), mnemonic: "Q" },
                { text: qsTr("Export"), mnemonic: "E", primary: true }
            ]
            initialFocus: 2
            onDismissed: win.quitConfirmVisible = false
            onChosen: (index) => {
                win.quitConfirmVisible = false;
                if (index === 1)
                    win.forceQuit();
                else if (index === 2)
                    backend.exportScan();
            }
        }
    }
}
