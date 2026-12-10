using System;
using System.Diagnostics;
using System.Drawing;
using System.Windows.Forms;
using GMap.NET;
using GMap.NET.WindowsForms;
using GMap.NET.WindowsForms.Markers;
using MissionPlanner;
using MissionPlanner.GCSViews;

public sealed class DualPosition : MissionPlanner.Plugin.Plugin
{
    public override string Name { get { return "Dual Position Monitor"; } }
    public override string Version { get { return "1.0"; } }
    public override string Author { get { return "Dual Position Monitor project"; } }
    const int Companion = 191, Autopilot = 1, MessageType = 48001;
    readonly object gate = new object();
    readonly Stopwatch clock = Stopwatch.StartNew();
    sealed class Sample
    {
        public PointLatLng Point;
        public long When;
        public Sample(double lat, double lon, long when)
        { Point = new PointLatLng(lat, lon); When = when; }
    }
    Sample estimate, gps, plotted;
    MAVLinkInterface port;
    int system;
    EventHandler<MAVLink.MAVLinkMessage> handler;
    Timer timer;
    GMapOverlay layer;
    GMapRoute trail;
    GMarkerGoogle red, blue;
    ToolStripMenuItem menu, demo, status;
    PointLatLng origin;
    long start;
    bool testing;
    GMapControl Map { get { return FlightData.instance.gMapControl1; } }
    public override bool Init() { return true; }
    public override bool Loaded()
    {
        Host.MainForm.Invoke((Action)delegate {
            layer = new GMapOverlay("DualPositionMonitor");
            Map.Overlays.Add(layer);
            trail = new GMapRoute("Jetson");
            trail.Stroke = new Pen(Color.Firebrick, 2);
            layer.Routes.Add(trail);
            menu = new ToolStripMenuItem("雙座標監看");
            status = new ToolStripMenuItem("等待資料") { Enabled = false };
            demo = new ToolStripMenuItem("離線測試（向北 5 m）") { CheckOnClick = true };
            demo.CheckedChanged += delegate {
                testing = demo.Checked;
                origin = Map.Position;
                start = clock.ElapsedMilliseconds;
                Bind(null, 0);
            };
            menu.DropDownItems.Add(status);
            menu.DropDownItems.Add(demo);
            Host.FDMenuMap.Items.Add(menu);
            timer = new Timer { Interval = 250 };
            timer.Tick += Tick;
            timer.Start();
        });
        return true;
    }
    void Bind(MAVLinkInterface next, int id)
    {
        if (port != null) port.OnPacketReceived -= handler;
        lock (gate) {
            handler = null;
            estimate = gps = null;
            port = next;
            system = id;
            if (next != null) {
                EventHandler<MAVLink.MAVLinkMessage> current = null;
                current = delegate(object sender, MAVLink.MAVLinkMessage msg) {
                    if (msg.sysid != id) return;
                    lock (gate) {
                        if (handler == current) Receive(msg);
                    }
                };
                handler = current;
            }
        }
        if (port != null) port.OnPacketReceived += handler;
        RemoveMarker(ref red);
        RemoveMarker(ref blue);
        ClearTrail();
    }
    static bool Valid(double lat, double lon)
    { return Math.Abs(lat) <= 90 && Math.Abs(lon) <= 180; }
    void Receive(MAVLink.MAVLinkMessage msg)
    {
        long now = clock.ElapsedMilliseconds;
        if (msg.compid == Autopilot && msg.msgid == (uint)MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT) {
            var g = (MAVLink.mavlink_gps_raw_int_t)msg.data;
            double lat = g.lat / 1e7, lon = g.lon / 1e7;
            gps = g.fix_type >= 3 && Valid(lat, lon) ? new Sample(lat, lon, now) : null;
        }
        if (msg.compid != Companion || msg.msgid != (uint)MAVLink.MAVLINK_MSG_ID.V2_EXTENSION) return;
        var v = (MAVLink.mavlink_v2_extension_t)msg.data;
        var p = v.payload;
        if (v.message_type != MessageType || p == null || p.Length < 12 ||
            p[0] != 'D' || p[1] != 'P' || p[2] != 'M' || p[3] != 1) return;
        double latitude = BitConverter.ToInt32(p, 4) / 1e7;
        double longitude = BitConverter.ToInt32(p, 8) / 1e7;
        if (Valid(latitude, longitude)) estimate = new Sample(latitude, longitude, now);
    }
    void RemoveMarker(ref GMarkerGoogle marker)
    {
        if (marker == null) return;
        layer.Markers.Remove(marker);
        marker.Dispose();
        marker = null;
    }
    void Mark(ref GMarkerGoogle marker, Sample s, GMarkerGoogleType icon, string label)
    {
        if (s == null) { RemoveMarker(ref marker); return; }
        if (marker == null) {
            marker = new GMarkerGoogle(s.Point, icon);
            layer.Markers.Add(marker);
        }
        marker.Position = s.Point;
        marker.ToolTipText = label;
        marker.ToolTipMode = icon == GMarkerGoogleType.red_dot ? MarkerTooltipMode.Always : MarkerTooltipMode.OnMouseOver;
    }
    static double Metres(PointLatLng a, PointLatLng b)
    {
        const double rad = Math.PI / 180;
        double x = Math.Sin((b.Lat - a.Lat) * rad / 2), y = Math.Sin((b.Lng - a.Lng) * rad / 2);
        double h = x*x + Math.Cos(a.Lat*rad)*Math.Cos(b.Lat*rad)*y*y;
        return 12742000 * Math.Asin(Math.Sqrt(Math.Min(1, h)));
    }
    void ClearTrail()
    {
        trail.Points.Clear();
        trail.IsVisible = false;
        plotted = null;
    }
    void Tick(object sender, EventArgs args)
    {
        long now = clock.ElapsedMilliseconds;
        Sample e, g;
        if (testing) {
            double t = (now-start)/1000.0, rad = Math.PI/180;
            double lat = Math.Max(-85, Math.Min(85, origin.Lat));
            double lon = (origin.Lng + 540 + 0.00018*Math.Sin(t/8)/Math.Cos(lat*rad))%360-180;
            g = new Sample(lat, lon, now);
            e = new Sample(lat + 5/(6371000*rad), lon, now);
        } else {
            var next = Host.comPort;
            if (next != null && (next.BaseStream == null || !next.BaseStream.IsOpen)) next = null;
            int id = next == null ? 0 : next.sysidcurrent;
            if (next != port || id != system) Bind(next, id);
            lock (gate) { e = estimate; g = gps; }
            if (e != null && now-e.When > 3000) e = null;
            if (g != null && now-g.When > 3000) g = null;
        }
        string label = testing ? "離線測試" : "Jetson";
        if (e == null) label += "｜等待估計座標";
        else if (g == null) label += "｜等待 GPS 3D 定位";
        else if (Math.Abs(e.When-g.When) > 1000) label += "｜兩筆接收時間差過大";
        else label += "｜GPS 水平偏差 " + Metres(e.Point,g.Point).ToString("F1") + " m";
        status.Text = label;
        Mark(ref blue, g, GMarkerGoogleType.blue_dot, testing ? "模擬 GPS" : "GPS_RAW_INT");
        Mark(ref red, e, GMarkerGoogleType.red_dot, label);
        if (e == null && plotted != null) ClearTrail();
        if (e != null && e != plotted) {
            if (plotted != null && e.When-plotted.When > 3000) ClearTrail();
            if (trail.Points.Count == 0 || !trail.Points[trail.Points.Count-1].Equals(e.Point)) {
                trail.Points.Add(e.Point);
                if (trail.Points.Count > 600) trail.Points.RemoveAt(0);
                trail.IsVisible = true;
                Map.UpdateRouteLocalPosition(trail);
            }
            plotted = e;
        }
        Map.Invalidate();
    }
    public override bool Exit()
    {
        Host.MainForm.Invoke((Action)delegate {
            if (timer == null) return;
            timer.Stop(); timer.Dispose();
            Bind(null, 0);
            Host.FDMenuMap.Items.Remove(menu); menu.Dispose();
            Map.Overlays.Remove(layer); layer.Dispose();
        });
        return true;
    }
}
