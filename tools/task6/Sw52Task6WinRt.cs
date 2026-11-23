using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using Windows.Devices.Bluetooth;
using Windows.Devices.Bluetooth.Advertisement;
using Windows.Devices.Bluetooth.GenericAttributeProfile;
using Windows.Storage.Streams;

// Host only. Native callbacks never execute PowerShell.
public sealed class Sw52Task6WinRt
{
    public sealed class Notice
    {
        public Guid Characteristic { get; set; }
        public long ElapsedMs { get; set; }
        public string Hex { get; set; }
    }

    private readonly ConcurrentQueue<Notice> notices = new ConcurrentQueue<Notice>();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly ulong address;
    private int seen;
    private int buffered;
    private int dropped;
    private BluetoothLEAdvertisementWatcher scan;

    public Sw52Task6WinRt(ulong targetAddress) { address = targetAddress; }

    public int Seen { get { return Volatile.Read(ref seen); } }
    public int Dropped { get { return Volatile.Read(ref dropped); } }

    public void StartScan(Guid serviceUuid)
    {
        StopScan();
        Interlocked.Exchange(ref seen, 0);
        scan = new BluetoothLEAdvertisementWatcher();
        scan.ScanningMode = BluetoothLEScanningMode.Active;
        scan.AdvertisementFilter.Advertisement.ServiceUuids.Add(serviceUuid);
        scan.Received += OnAdvertisement;
        scan.Start();
    }

    public void StopScan()
    {
        if (scan == null) return;
        scan.Received -= OnAdvertisement;
        scan.Stop();
        scan = null;
    }

    private void OnAdvertisement(BluetoothLEAdvertisementWatcher sender, BluetoothLEAdvertisementReceivedEventArgs args)
    {
        if (args.BluetoothAddress == address) Interlocked.Increment(ref seen);
    }

    // Windows PowerShell 5.1 CodeDOM needs the WinRT task projection resolved at runtime.
    private static Task<T> ToTask<T>(object operation)
    {
        foreach (var method in typeof(System.WindowsRuntimeSystemExtensions).GetMethods())
        {
            if (method.Name != "AsTask" || !method.IsGenericMethodDefinition) continue;
            var args = method.GetGenericArguments();
            var parameters = method.GetParameters();
            if (args.Length != 1 || parameters.Length != 1 ||
                parameters[0].ParameterType.Name != "IAsyncOperation`1") continue;
            return (Task<T>)method.MakeGenericMethod(typeof(T)).Invoke(null, new object[] { operation });
        }
        throw new InvalidOperationException("WinRT IAsyncOperation AsTask projection unavailable");
    }

    public Task<BluetoothLEDevice> OpenDevice()
    {
        return ToTask<BluetoothLEDevice>(BluetoothLEDevice.FromBluetoothAddressAsync(address));
    }

    public static async Task<GattDeviceService> OpenService(BluetoothLEDevice device, Guid uuid)
    {
        var result = await ToTask<GattDeviceServicesResult>(device.GetGattServicesForUuidAsync(uuid, BluetoothCacheMode.Uncached)).ConfigureAwait(false);
        if (result.Status != GattCommunicationStatus.Success || result.Services.Count != 1)
        {
            foreach (var service in result.Services) service.Dispose();
            throw new InvalidOperationException("Service discovery: " + result.Status + " count=" + result.Services.Count);
        }
        return result.Services[0];
    }

    public static async Task<GattCharacteristic> OpenCharacteristic(GattDeviceService service, Guid uuid)
    {
        var result = await ToTask<GattCharacteristicsResult>(service.GetCharacteristicsForUuidAsync(uuid, BluetoothCacheMode.Uncached)).ConfigureAwait(false);
        if (result.Status != GattCommunicationStatus.Success || result.Characteristics.Count != 1)
            throw new InvalidOperationException("Characteristic discovery: " + uuid + " " + result.Status);
        return result.Characteristics[0];
    }

    public static Task<GattReadResult> Read(GattCharacteristic characteristic)
    {
        return ToTask<GattReadResult>(characteristic.ReadValueAsync(BluetoothCacheMode.Uncached));
    }

    public static async Task<GattWriteResult> Write(GattCharacteristic characteristic, byte[] data)
    {
        IBuffer buffer;
        if (data.Length == 0)
        {
            buffer = new Windows.Storage.Streams.Buffer(1);
            buffer.Length = 0;
        }
        else
        {
            using (var writer = new DataWriter())
            {
                writer.WriteBytes(data);
                buffer = writer.DetachBuffer();
            }
        }

        var completion = await ToTask<GattWriteResult>(characteristic.WriteValueWithResultAsync(buffer, GattWriteOption.WriteWithResponse)).ConfigureAwait(false);
        GC.KeepAlive(buffer);
        return completion;
    }

    public static int WriteError(GattWriteResult value) { return value.ProtocolError.HasValue ? (int)value.ProtocolError.Value : -1; }
    public static uint GetMtu(GattDeviceService service) { return service.Session.MaxPduSize; }

    public static Task<GattCommunicationStatus> Configure(GattCharacteristic characteristic, bool notify)
    {
        var value = notify ? GattClientCharacteristicConfigurationDescriptorValue.Notify
                           : GattClientCharacteristicConfigurationDescriptorValue.None;
        return ToTask<GattCommunicationStatus>(characteristic.WriteClientCharacteristicConfigurationDescriptorAsync(value));
    }

    public static int ReadError(GattReadResult value)
    {
        return value.ProtocolError.HasValue ? (int)value.ProtocolError.Value : -1;
    }

    public static async Task<GattDescriptor[]> Descriptors(GattCharacteristic characteristic)
    {
        var r = await ToTask<GattDescriptorsResult>(characteristic.GetDescriptorsAsync(BluetoothCacheMode.Uncached)).ConfigureAwait(false);
        if (r.Status != GattCommunicationStatus.Success)
            throw new InvalidOperationException("Descriptor discovery: " + r.Status);
        var descriptors = new GattDescriptor[r.Descriptors.Count];
        for (int i = 0; i < descriptors.Length; i++) descriptors[i] = r.Descriptors[i];
        return descriptors;
    }

    public static Task<GattReadResult> ReadDescriptor(GattDescriptor descriptor)
    {
        return ToTask<GattReadResult>(descriptor.ReadValueAsync(BluetoothCacheMode.Uncached));
    }

    public static string ReadHex(GattReadResult value) { return BufferHex(value.Value); }

    private static string BufferHex(IBuffer buffer)
    {
        if (buffer == null) return "";
        using (var reader = DataReader.FromBuffer(buffer))
        {
            byte[] bytes = new byte[buffer.Length];
            reader.ReadBytes(bytes);
            return BitConverter.ToString(bytes).Replace("-", "");
        }
    }

    public void Attach(GattCharacteristic characteristic) { characteristic.ValueChanged += OnValue; }
    public void Detach(GattCharacteristic characteristic) { characteristic.ValueChanged -= OnValue; }

    private void OnValue(GattCharacteristic sender, GattValueChangedEventArgs args)
    {
        if (Interlocked.Increment(ref buffered) > 1024)
        {
            Interlocked.Decrement(ref buffered);
            Interlocked.Increment(ref dropped);
            return;
        }
        try
        {
            notices.Enqueue(new Notice { Characteristic = sender.Uuid, ElapsedMs = clock.ElapsedMilliseconds,
                                         Hex = BufferHex(args.CharacteristicValue) });
        }
        catch
        {
            Interlocked.Decrement(ref buffered);
            Interlocked.Increment(ref dropped);
        }
    }

    public Notice Take()
    {
        Notice item;
        if (!notices.TryDequeue(out item)) return null;
        Interlocked.Decrement(ref buffered);
        return item;
    }
}
