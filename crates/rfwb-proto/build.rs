fn main() -> Result<(), Box<dyn std::error::Error>> {
    let proto_file = "../../proto/rfwb/v1/rfwb.proto";
    let include_dir = "../../proto";

    println!("cargo:rerun-if-changed={proto_file}");

    let file_descriptors = protox::compile([proto_file], [include_dir])?;
    prost_build::compile_fds(file_descriptors)?;

    Ok(())
}
