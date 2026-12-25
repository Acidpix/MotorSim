//! The part of NVIDIA NGX this program calls, reached through the graphics driver at run time.
//!
//! The driver installs the NGX core (`_nvngx.dll`) and, from version 620, DLSS Ray Reconstruction
//! itself. Both are opened here by their path, as Blender's Cycles does: nothing of NVIDIA is
//! needed to build this program, linked into it or shipped with it. The declarations below are
//! our own and cover only the calls in use.

use ash::vk;
use std::ffi::{CStr, CString, c_char, c_void};
use std::os::windows::ffi::{OsStrExt, OsStringExt};
use std::path::PathBuf;
use std::ptr;
use std::sync::OnceLock;

/// Identifies this program to the driver.
const PROJECT: &CStr = c"5b0c7a0e-6d0f-4f6b-9a55-3f1b2d6a9c41";
const ENGINE_VERSION: &CStr = c"1.0";
/// Version of the interface these declarations follow (1.5.0).
const API_VERSION: u32 = 0x15;
const RAY_RECONSTRUCTION: u32 = 13;

/// Status of a call; see [`check`].
type Status = u32;
/// Parameter block: a C++ object of the driver, used through its table of virtual functions.
pub type Params = *mut *const [*const c_void; 17];
/// A created feature.
pub type Handle = *mut c_void;

#[repr(C)]
struct PathList {
    paths: *const *const u16,
    len: u32,
}

#[repr(C)]
struct Logging {
    callback: *const c_void,
    level: u32,
    only_callback: bool,
}

#[repr(C)]
struct CommonInfo {
    paths: PathList,
    internal: *mut c_void,
    logging: Logging,
}

#[repr(C)]
struct ProjectDesc {
    id: *const c_char,
    engine: u32,
    engine_version: *const c_char,
}

#[repr(C)]
struct Identifier {
    /// 1: by project.
    kind: u32,
    project: ProjectDesc,
}

#[repr(C)]
struct Discovery {
    version: u32,
    feature: u32,
    identifier: Identifier,
    data_path: *const u16,
    common: *const CommonInfo,
}

#[repr(C)]
struct Requirement {
    /// Bits of what is missing, 0 if supported.
    missing: u32,
    min_architecture: u32,
    min_os: [c_char; 255],
}

/// An image given to the feature.
#[repr(C)]
pub struct Image {
    pub view: vk::ImageView,
    pub image: vk::Image,
    pub range: vk::ImageSubresourceRange,
    pub format: vk::Format,
    pub width: u32,
    pub height: u32,
    /// 0: image view.
    pub kind: u32,
    pub writable: bool,
}

macro_rules! core {
    ($($field:ident = $symbol:literal: fn($($arg:ty),*);)*) => {
        /// Entry points of the NGX core.
        pub struct Core {
            $($field: unsafe extern "C" fn($($arg),*) -> Status,)*
        }

        impl Core {
            /// # Safety
            /// `lib` must be the NGX core.
            unsafe fn from(lib: &libloading::Library) -> Result<Core, libloading::Error> {
                // SAFETY: the signatures are those of NVIDIA's published interface.
                unsafe { Ok(Core { $($field: *lib.get(concat!($symbol, "\0").as_bytes())?,)* }) }
            }
        }
    };
}

core! {
    instance_extensions = "NVSDK_NGX_VULKAN_GetFeatureInstanceExtensionRequirements": fn(*const Discovery, *mut u32, *mut *mut vk::ExtensionProperties);
    device_extensions = "NVSDK_NGX_VULKAN_GetFeatureDeviceExtensionRequirements": fn(vk::Instance, vk::PhysicalDevice, *const Discovery, *mut u32, *mut *mut vk::ExtensionProperties);
    requirements = "NVSDK_NGX_VULKAN_GetFeatureRequirements": fn(vk::Instance, vk::PhysicalDevice, *const Discovery, *mut Requirement);
    init = "NVSDK_NGX_VULKAN_Init_ProjectID_Ext": fn(*const c_char, u32, *const c_char, *const u16, vk::Instance, vk::PhysicalDevice, vk::Device, vk::PFN_vkGetInstanceProcAddr, vk::PFN_vkGetDeviceProcAddr, u32, *const CommonInfo);
    capability_parameters = "NVSDK_NGX_VULKAN_GetCapabilityParameters": fn(*mut Params);
    destroy_parameters = "NVSDK_NGX_VULKAN_DestroyParameters": fn(Params);
    create_feature = "NVSDK_NGX_VULKAN_CreateFeature1": fn(vk::Device, vk::CommandBuffer, u32, Params, *mut Handle);
    evaluate_feature = "NVSDK_NGX_VULKAN_EvaluateFeature": fn(vk::CommandBuffer, Handle, Params, *const c_void);
    release_feature = "NVSDK_NGX_VULKAN_ReleaseFeature": fn(Handle);
    shutdown = "NVSDK_NGX_VULKAN_Shutdown1": fn(vk::Device, *mut u32);
}

/// Failure of a call, with NVIDIA's code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Failure(pub u32);

impl std::fmt::Display for Failure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        use sim_core::t;
        let what = match self.0 & 0xfffff {
            1 => t!("non pris en charge par cette carte", "not supported by this card"),
            11 => t!("bibliothèque introuvable", "library not found"),
            12 => t!("pilote NVIDIA trop ancien", "NVIDIA driver too old"),
            13 => t!("mémoire graphique insuffisante", "not enough graphics memory"),
            17 => t!("refusé par NVIDIA", "denied by NVIDIA"),
            _ => t!("erreur du pilote", "driver error"),
        };
        write!(f, "{what} ({:#x})", self.0)
    }
}

fn check(s: Status) -> Result<(), Failure> {
    if s & 0xfff0_0000 == 0xbad0_0000 { Err(Failure(s)) } else { Ok(()) }
}

/// Zero-terminated wide string.
fn wide(s: &std::ffi::OsStr) -> Vec<u16> {
    s.encode_wide().chain([0]).collect()
}

#[link(name = "advapi32")]
unsafe extern "system" {
    fn RegGetValueW(key: isize, subkey: *const u16, value: *const u16, flags: u32, kind: *mut u32, data: *mut c_void, size: *mut u32) -> i32;
}

/// Folder of the NGX core, that the driver writes in the registry.
fn driver_folder() -> Option<PathBuf> {
    const LOCAL_MACHINE: isize = 0x8000_0002_u32 as i32 as isize;
    const STRING_ONLY: u32 = 2;
    let service = r"SYSTEM\CurrentControlSet\Services\nvlddmkm";
    [(format!(r"{service}\Parameters\NGXCore"), "NGXPath"), (format!(r"{service}\NGXCore"), "NGXPath"), (r"SOFTWARE\NVIDIA Corporation\Global\NGXCore".into(), "FullPath")].iter().find_map(|(key, value)| {
        let mut text = [0u16; 1024];
        let mut size = size_of_val(&text) as u32;
        let (key, value) = (wide(key.as_ref()), wide(value.as_ref()));
        // SAFETY: both names end with a zero and `size` is the size of `text` in bytes.
        let r = unsafe { RegGetValueW(LOCAL_MACHINE, key.as_ptr(), value.as_ptr(), STRING_ONLY, ptr::null_mut(), text.as_mut_ptr().cast(), &raw mut size) };
        let len = text.iter().position(|c| *c == 0)?;
        let folder = PathBuf::from(std::ffi::OsString::from_wide(&text[..len]));
        (r == 0 && folder.is_absolute() && folder.is_dir()).then_some(folder)
    })
}

/// The NGX core of the driver, opened once and kept; `None` without a recent NVIDIA driver.
pub fn core() -> Option<&'static Core> {
    static CORE: OnceLock<Option<Core>> = OnceLock::new();
    CORE.get_or_init(|| {
        let path = driver_folder()?.join("_nvngx.dll");
        // SAFETY: a library of the installed graphics driver, by its full path. It is never closed.
        unsafe {
            let lib = libloading::Library::new(path).ok()?;
            let core = Core::from(&lib).ok();
            std::mem::forget(lib);
            core
        }
    })
    .as_ref()
}

/// Calls `f` with the description of the feature and of this program.
fn describe<T>(f: impl FnOnce(&Discovery) -> T) -> T {
    // The core writes its logs there, if it writes any. It looks for the feature next to the
    // executable, then in the driver.
    let data = wide(std::env::temp_dir().as_os_str());
    let common = CommonInfo { paths: PathList { paths: ptr::null(), len: 0 }, internal: ptr::null_mut(), logging: Logging { callback: ptr::null(), level: 0, only_callback: false } };
    f(&Discovery {
        version: API_VERSION,
        feature: RAY_RECONSTRUCTION,
        identifier: Identifier { kind: 1, project: ProjectDesc { id: PROJECT.as_ptr(), engine: 0, engine_version: ENGINE_VERSION.as_ptr() } },
        data_path: data.as_ptr(),
        common: &raw const common,
    })
}

/// Copies the names of a list that belongs to the driver.
///
/// # Safety
/// `list` must point to `n` properties, or `n` be 0.
unsafe fn names(list: *const vk::ExtensionProperties, n: u32) -> Vec<&'static CStr> {
    if list.is_null() || n == 0 {
        return Vec::new();
    }
    // SAFETY: see above. The names are wanted for the life of the program: leaked, a few bytes once.
    let list = unsafe { std::slice::from_raw_parts(list, n as usize) };
    list.iter().filter_map(|e| e.extension_name_as_c_str().ok()).map(|s| &*Box::leak(CString::from(s).into_boxed_c_str())).collect()
}

impl Core {
    /// Vulkan instance extensions the feature wants; none if it does not say (driver 621 answers
    /// "not implemented").
    pub fn instance_extensions(&self) -> Vec<&'static CStr> {
        let (mut n, mut list) = (0, ptr::null_mut());
        // SAFETY: the outputs outlive the call, and the driver fills them on success.
        unsafe {
            match check(describe(|d| (self.instance_extensions)(d, &raw mut n, &raw mut list))) {
                Ok(()) => names(list, n),
                Err(_) => Vec::new(),
            }
        }
    }

    /// Vulkan device extensions the feature wants.
    ///
    /// # Safety
    /// The handles must be valid.
    pub unsafe fn device_extensions(&self, instance: vk::Instance, card: vk::PhysicalDevice) -> Result<Vec<&'static CStr>, Failure> {
        let (mut n, mut list) = (0, ptr::null_mut());
        // SAFETY: the outputs outlive the call, and the driver fills them on success.
        unsafe {
            check(describe(|d| (self.device_extensions)(instance, card, d, &raw mut n, &raw mut list)))?;
            Ok(names(list, n))
        }
    }

    /// Bits of what this machine lacks for the feature: 1 library, 2 driver, 4 card, 8 system.
    ///
    /// # Safety
    /// The handles must be valid.
    pub unsafe fn missing(&self, instance: vk::Instance, card: vk::PhysicalDevice) -> Result<u32, Failure> {
        let mut r = Requirement { missing: 0, min_architecture: 0, min_os: [0; 255] };
        // SAFETY: `r` outlives the call.
        check(unsafe { describe(|d| (self.requirements)(instance, card, d, &raw mut r)) })?;
        Ok(r.missing)
    }

    /// Starts NGX on a device and returns its parameter block.
    ///
    /// # Safety
    /// The handles must be valid until [`Core::stop`].
    pub unsafe fn start(&self, instance: vk::Instance, card: vk::PhysicalDevice, device: vk::Device, gipa: vk::PFN_vkGetInstanceProcAddr, gdpa: vk::PFN_vkGetDeviceProcAddr) -> Result<Params, Failure> {
        // SAFETY: as above; the description lives through the call.
        unsafe {
            check(describe(|d| {
                let p = &d.identifier.project;
                (self.init)(p.id, p.engine, p.engine_version, d.data_path, instance, card, device, gipa, gdpa, d.version, d.common)
            }))?;
            let mut params: Params = ptr::null_mut();
            let r = check((self.capability_parameters)(&raw mut params)).and_then(|()| match get_i32(params, c"SuperSamplingDenoising.Available") {
                Some(1..) => Ok(()),
                _ => Err(Failure(0xbad0_0001)),
            });
            if let Err(e) = r {
                self.stop(params, device);
                return Err(e);
            }
            Ok(params)
        }
    }

    /// Ends what [`Core::start`] began.
    ///
    /// # Safety
    /// No feature may be left, and the device must be idle.
    pub unsafe fn stop(&self, params: Params, device: vk::Device) {
        // SAFETY: as above. A failure to free leaves nothing to do.
        unsafe {
            if !params.is_null() {
                (self.destroy_parameters)(params);
            }
            // The driver writes the number of devices left.
            let mut left = 0;
            (self.shutdown)(device, &raw mut left);
        }
    }

    /// Records the creation of the feature described by `params`.
    ///
    /// # Safety
    /// `cmd` must be recording on `device`.
    pub unsafe fn create(&self, device: vk::Device, cmd: vk::CommandBuffer, params: Params) -> Result<Handle, Failure> {
        let mut h = ptr::null_mut();
        // SAFETY: as above.
        check(unsafe { (self.create_feature)(device, cmd, RAY_RECONSTRUCTION, params, &raw mut h) })?;
        Ok(h)
    }

    /// Records one use of the feature.
    ///
    /// # Safety
    /// `cmd` must be recording and everything `params` points to must be alive.
    pub unsafe fn evaluate(&self, cmd: vk::CommandBuffer, feature: Handle, params: Params) -> Result<(), Failure> {
        // SAFETY: as above.
        check(unsafe { (self.evaluate_feature)(cmd, feature, params, ptr::null()) })
    }

    /// Frees a feature.
    ///
    /// # Safety
    /// The device must have finished using it.
    pub unsafe fn release(&self, feature: Handle) {
        // SAFETY: as above.
        unsafe { (self.release_feature)(feature) };
    }
}

// Places in the table of virtual functions. The interface declares `Set` for u64, f32, f64, u32,
// i32, two Direct3D resources and a pointer, then `Get` alike; Microsoft's compiler lays overloads
// out from the last to the first.
const SET_POINTER: usize = 0;
const SET_I32: usize = 3;
const SET_U32: usize = 4;
const SET_F32: usize = 6;
const GET_POINTER: usize = 8;
const GET_I32: usize = 11;
const GET_U32: usize = 12;

macro_rules! accessor {
    ($(#[$doc:meta])* set $name:ident: $ty:ty = $slot:ident) => {
        $(#[$doc])*
        ///
        /// # Safety
        /// `p` must come from [`Core::start`].
        pub unsafe fn $name(p: Params, key: &CStr, value: $ty) {
            // SAFETY: the slot holds a function of this signature.
            unsafe { std::mem::transmute::<*const c_void, unsafe extern "C" fn(Params, *const c_char, $ty)>((**p)[$slot])(p, key.as_ptr(), value) }
        }
    };
    ($(#[$doc:meta])* get $name:ident: $ty:ty = $slot:ident, $zero:expr) => {
        $(#[$doc])*
        ///
        /// # Safety
        /// `p` must come from [`Core::start`].
        pub unsafe fn $name(p: Params, key: &CStr) -> Option<$ty> {
            let mut value: $ty = $zero;
            // SAFETY: the slot holds a function of this signature.
            let r = unsafe { std::mem::transmute::<*const c_void, unsafe extern "C" fn(Params, *const c_char, *mut $ty) -> Status>((**p)[$slot])(p, key.as_ptr(), &raw mut value) };
            check(r).ok().map(|()| value)
        }
    };
}

accessor!(/// Sets a pointer.
    set set_pointer: *const c_void = SET_POINTER);
accessor!(/// Sets a signed integer.
    set set_i32: i32 = SET_I32);
accessor!(/// Sets an unsigned integer.
    set set_u32: u32 = SET_U32);
accessor!(/// Sets a number.
    set set_f32: f32 = SET_F32);
accessor!(/// Reads a pointer.
    get get_pointer: *const c_void = GET_POINTER, ptr::null());
accessor!(/// Reads a signed integer.
    get get_i32: i32 = GET_I32, 0);
accessor!(/// Reads an unsigned integer.
    get get_u32: u32 = GET_U32, 0);

/// Resolution to trace for an image of `size`.
///
/// # Safety
/// `p` must come from [`Core::start`].
pub unsafe fn traced_size(p: Params, size: [u32; 2], quality: i32) -> Result<[u32; 2], Failure> {
    // SAFETY: the driver gives the function that fills the parameters, of this signature.
    unsafe {
        let f = get_pointer(p, c"DLSSDOptimalSettingsCallback").filter(|f| !f.is_null()).ok_or(Failure(0xbad0_000c))?;
        set_u32(p, c"Width", size[0]);
        set_u32(p, c"Height", size[1]);
        set_i32(p, c"PerfQualityValue", quality);
        set_i32(p, c"RTXValue", 0);
        check(std::mem::transmute::<*const c_void, unsafe extern "C" fn(Params) -> Status>(f)(p))?;
        match (get_u32(p, c"OutWidth"), get_u32(p, c"OutHeight")) {
            (Some(w @ 1..), Some(h @ 1..)) => Ok([w, h]),
            _ => Err(Failure(0xbad0_0005)),
        }
    }
}
