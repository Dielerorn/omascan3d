import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

// One line of the readout: what it is on the left, the reading on the right.
Item {
    id: row
    property string label: ""
    property string value: ""
    property color valueColor: "white"
    property string tip: ""
    implicitHeight: 20

    RowLayout {
        anchors.fill: parent
        Label { text: row.label; color: "#a0a0a8"; font.pixelSize: 12 }
        Item { Layout.fillWidth: true }
        Label { text: row.value; color: row.valueColor; font.pixelSize: 13 }
    }
    Tip { text: row.tip }
}
